/*
 * SignedDistanceField.hpp
 *
 *  Created on: Aug 16, 2017
 *     Authors: Takahiro Miki, Peter Fankhauser
 *   Institute: ETH Zurich, ANYbotics
 */

#include <limits>
#include <algorithm>
#include <string>
#include <vector>
#include <utility>
#include <memory>
#include <stdexcept>

#include "grid_map_sdf/SignedDistanceField.hpp"
#include "grid_map_sdf/distance_transform/dt.hpp"

#include "grid_map_core/GridMap.hpp"



namespace grid_map
{
    using namespace distance_transform; // NOLINT

    SignedDistanceField::SignedDistanceField()
        : maxDistance_(std::numeric_limits<float>::max()),
          zIndexStartHeight_(0.0),
          resolution_(0.0),
          lowestHeight_(-1e5) // We need some precision.
    {
    }

    SignedDistanceField::~SignedDistanceField()
    {
    }

    void SignedDistanceField::swap(SignedDistanceField& other)
    {
        if (this == &other) { return; }
        std::scoped_lock lock(sdfMutex_, other.sdfMutex_);
        using std::swap;
        swap(size_, other.size_);
        swap(position_, other.position_);
        swap(data_, other.data_);
        swap(maxDistance_, other.maxDistance_);
        swap(zIndexStartHeight_, other.zIndexStartHeight_);
        swap(resolution_, other.resolution_);
    }

    void SignedDistanceField::calculateSignedDistanceField(
        const GridMap& gridMap, const std::string& layer,
        const double heightClearance)
    {
        std::lock_guard<std::mutex> lock(sdfMutex_);
        data_.clear();
        resolution_ = gridMap.getResolution();
        position_ = gridMap.getPosition();
        size_ = gridMap.getSize();
        Matrix map = gridMap.get(layer); // Copy!

        float minHeight = map.minCoeffOfFinites();
        if (!std::isfinite(minHeight)) { 
            // std::cerr << "Warning: minHeight is not finite, setting to " << lowestHeight_ << std::endl;
            minHeight = lowestHeight_; }
        float maxHeight = map.maxCoeffOfFinites();
        if (!std::isfinite(maxHeight)) { 
            // std::cerr << "Warning: maxHeight is not finite, setting to " << lowestHeight_ << std::endl;
            maxHeight = lowestHeight_; }
        
        

        // maxHeight, minHeight (TODO Make this an option).
        const float valueForEmptyCells = lowestHeight_;
        for (int i = 0; i < map.size(); ++i)
        {
            if (std::isnan(map(i))) { map(i) = valueForEmptyCells; }
        }

        // Height range of the signed distance field is higher than the max height.
        maxHeight += heightClearance;
        // if (minHeight >= maxHeight) {
        //     std::cerr << "Error: Invalid height range: minHeight=" << minHeight << ", maxHeight=" << maxHeight << std::endl;
        //     throw std::runtime_error("Invalid height range for SDF computation");
        // }



        Matrix sdfElevationAbove = Matrix::Ones(map.rows(), map.cols()) * maxDistance_;
        Matrix sdfLayer = Matrix::Zero(map.rows(), map.cols());
        std::vector<Matrix> sdf;
        zIndexStartHeight_ = minHeight;

        // Calculate signed distance field from bottom.
        int sliceCount = 0;
        for (float h = minHeight; h < maxHeight; h += resolution_)
        {
            Eigen::Matrix<bool, Eigen::Dynamic, Eigen::Dynamic> obstacleFreeField = map.array() < h;
            Eigen::Matrix<bool, Eigen::Dynamic,
                          Eigen::Dynamic> obstacleField = obstacleFreeField.array() < 1;
            Matrix sdfObstacle = getPlanarSignedDistanceField(obstacleField);
            Matrix sdfObstacleFree = getPlanarSignedDistanceField(obstacleFreeField);
            Matrix sdf2d;
            // If 2d sdfObstacleFree calculation failed, neglect this SDF
            // to avoid extreme small distances (-INF).
            if ((sdfObstacleFree.array() >= INF).any()) { 
                // std::cerr << "Warning: sdfObstacleFree contains INF at height " << h << ", using sdfObstacle" << std::endl;
           
                sdf2d = sdfObstacle; 
            }
            else
            {
                sdf2d = sdfObstacle - sdfObstacleFree;
            }
            sdf2d *= resolution_;
            for (int i = 0; i < sdfElevationAbove.size(); ++i)
            {
                if (sdfElevationAbove(i) == maxDistance_ && map(i) <= h)
                {
                    sdfElevationAbove(i) = h - map(i);
                }
                else if (sdfElevationAbove(i) != maxDistance_ && map(i) <= h)
                {
                    sdfElevationAbove(i) = sdfLayer(i) + resolution_;
                }
                if (sdf2d(i) == 0) { sdfLayer(i) = h - map(i); }
                else if (sdf2d(i) < 0)
                {
                    sdfLayer(i) = -std::min(fabs(sdf2d(i)), fabs(map(i) - h));
                }
                else { sdfLayer(i) = std::min(sdf2d(i), sdfElevationAbove(i)); }
            }
            data_.push_back(sdfLayer);
            sliceCount++;
        }
        // std::cout << "SDF: Generated " << sliceCount << " slices, data_.size()=" << data_.size() << std::endl;
        // if (data_.empty()) {
        //     std::cerr << "Error: No SDF layers computed! minHeight=" << minHeight << ", maxHeight=" << maxHeight << std::endl;
        //     throw std::runtime_error("Failed to compute SDF layers");
        // }
    }

    grid_map::Matrix SignedDistanceField::getPlanarSignedDistanceField(
        Eigen::Matrix<bool,
                      Eigen::Dynamic,
                      Eigen::Dynamic>& data) const
    {
        auto input = std::make_unique<image<uchar>>(data.rows(), data.cols(), true);

        for (int y = 0; y < input->height(); y++)
        {
            for (int x = 0; x < input->width(); x++)
            {
                imRef(input, x, y) = data(x, y);
            }
        }

        // Compute dt.
        std::unique_ptr<image<float>> out(dt(input.get()));

        Matrix result(data.rows(), data.cols());

        // Take square roots.
        for (int y = 0; y < out->height(); y++)
        {
            for (int x = 0; x < out->width(); x++)
            {
                result(x, y) = sqrt(imRef(out, x, y));
            }
        }
        return result;
    }

    SignedDistanceField::DistanceModel SignedDistanceField::getContinuousDistanceModel(const Position3& position) const
    {
        std::lock_guard<std::mutex> lock(sdfMutex_);
        if (!position.allFinite()) throw std::invalid_argument("SDF query must be finite.");
        if (data_.empty()) return {maxDistance_,Vector3::Zero()};
        const int counts[3]={size_.x(),size_.y(),static_cast<int>(data_.size())};
        const Vector3 index((size_.x()-1)*.5-(position.x()-position_.x())/resolution_,
                            (size_.y()-1)*.5-(position.y()-position_.y())/resolution_,
                            (position.z()-zIndexStartHeight_)/resolution_);
        int first[3];
        Eigen::Vector4d weights[3],derivatives[3];
        for(int axis=0;axis<3;++axis) {
            // Continue edge differences linearly. Explicit linear weights avoid
            // cancellation of cubic terms for queries far outside the field.
            if (counts[axis] == 1) {
                first[axis] = 0;
                weights[axis] << 0, 1, 0, 0;
                derivatives[axis].setZero();
                continue;
            }
            first[axis] = static_cast<int>(std::floor(std::clamp(index[axis], 0.0, double(counts[axis] - 2))));
            const double t = index[axis] - first[axis], t2 = t*t, t3 = t2*t;
            if (index[axis] < 0 || index[axis] > counts[axis] - 1) {
                weights[axis] << 0, 1-t, t, 0;
                derivatives[axis] << 0, -1, 1, 0;
            } else {
                weights[axis] << -.5*t+t2-.5*t3, 1-2.5*t2+1.5*t3,
                                  .5*t+2*t2-1.5*t3, -.5*t2+.5*t3;
                derivatives[axis] << -.5+2*t-1.5*t2, -5*t+4.5*t2,
                                      .5+4*t-4.5*t2, -t+1.5*t2;
            }
        }
        const auto sample=[&](int x,int y,int z) {
            int indices[3][2];double coefficients[3][2];
            const int requested[3]={x,y,z};
            for(int axis=0;axis<3;++axis) {
                const int count=counts[axis],p=requested[axis];
                indices[axis][0]=std::clamp(p,0,count-1);
                indices[axis][1]=indices[axis][0];
                coefficients[axis][0]=1;coefficients[axis][1]=0;
                if(count>1 && (p<0 || p>=count)) {
                    indices[axis][1]=p<0?1:count-2;
                    const int offset=p<0?-p:p-count+1;
                    coefficients[axis][0]=1+offset;coefficients[axis][1]=-offset;
                }
            }
            double value=0;
            for(int i=0;i<2;++i) for(int j=0;j<2;++j) for(int k=0;k<2;++k)
                value+=coefficients[0][i]*coefficients[1][j]*coefficients[2][k]*
                    data_[indices[2][k]](indices[0][i],indices[1][j]);
            return value;
        };
        DistanceModel model{0,Vector3::Zero()};
        for(int i=0;i<4;++i) for(int j=0;j<4;++j) for(int k=0;k<4;++k) {
            const double d=sample(first[0]+i-1,first[1]+j-1,first[2]+k-1);
            model.distance+=d*weights[0][i]*weights[1][j]*weights[2][k];
            model.gradient.x()+=d*derivatives[0][i]*weights[1][j]*weights[2][k];
            model.gradient.y()+=d*weights[0][i]*derivatives[1][j]*weights[2][k];
            model.gradient.z()+=d*weights[0][i]*weights[1][j]*derivatives[2][k];
        }
        model.gradient= model.gradient.cwiseProduct(Vector3(-1,-1,1))/resolution_;
        return model;
    }

    double SignedDistanceField::getDistanceAt(const Position3& position) const
    {
        std::lock_guard<std::mutex> lock(sdfMutex_);
        if (data_.empty()) {
        std::cerr << "Error: SDF data is empty!" << std::endl;
        return maxDistance_; // Return a safe default value
        }


        double xCenter = size_.x() / 2.0;
        double yCenter = size_.y() / 2.0;
        int i = std::round(xCenter - (position.x() - position_.x()) / resolution_);
        int j = std::round(yCenter - (position.y() - position_.y()) / resolution_);
        int k = std::round((position.z() - zIndexStartHeight_) / resolution_);
        i = std::max(i, 0);
        i = std::min(i, size_.x() - 1);
        j = std::max(j, 0);
        j = std::min(j, size_.y() - 1);
        k = std::max(k, 0);
        k = std::min(k, static_cast<int>(data_.size()) - 1);
        return data_[k](i, j);
    }

    double SignedDistanceField::getInterpolatedDistanceAt(const Position3& position) const
    {
        double xCenter = size_.x() / 2.0;
        double yCenter = size_.y() / 2.0;
        int i = std::round(xCenter - (position.x() - position_.x()) / resolution_);
        int j = std::round(yCenter - (position.y() - position_.y()) / resolution_);
        int k = std::round((position.z() - zIndexStartHeight_) / resolution_);
        i = std::max(i, 0);
        i = std::min(i, size_.x() - 1);
        j = std::max(j, 0);
        j = std::min(j, size_.y() - 1);
        k = std::max(k, 0);
        k = std::min(k, static_cast<int>(data_.size()) - 1);
        Vector3 gradient = getDistanceGradientAt(position);
        double xp = position_.x() + ((size_.x() - i) - xCenter) * resolution_;
        double yp = position_.y() + ((size_.y() - j) - yCenter) * resolution_;
        double zp = zIndexStartHeight_ + k * resolution_;
        Vector3 error = position - Vector3(xp, yp, zp);
        return data_[k](i, j) + gradient.dot(error);
    }

    Vector3 SignedDistanceField::getDistanceGradientAt(const Position3& position) const
    {
    
        double xCenter = size_.x() / 2.0;
        double yCenter = size_.y() / 2.0;
        int i = std::round(xCenter - (position.x() - position_.x()) / resolution_);
        int j = std::round(yCenter - (position.y() - position_.y()) / resolution_);
        int k = std::round((position.z() - zIndexStartHeight_) / resolution_);
        i = std::max(i, 1);
        i = std::min(i, size_.x() - 2);
        j = std::max(j, 1);
        j = std::min(j, size_.y() - 2);
        k = std::max(k, 1);
        k = std::min(k, static_cast<int>(data_.size()) - 2);


        double dx = (data_[k](i - 1, j) - data_[k](i + 1, j)) / (2 * resolution_);
        double dy = (data_[k](i, j - 1) - data_[k](i, j + 1)) / (2 * resolution_);
        double dz = (data_[k + 1](i, j) - data_[k - 1](i, j)) / (2 * resolution_);
        return Vector3(dx, dy, dz);
    }

    void SignedDistanceField::convertToPointCloud(pcl::PointCloud<pcl::PointXYZI>& points) const
    {
        double xCenter = size_.x() / 2.0;
        double yCenter = size_.y() / 2.0;
        for (int z = 0; z < static_cast<int>(data_.size()); z++)
        {
            for (int y = 0; y < static_cast<int>(size_.y()); y++)
            {
                for (int x = 0; x < static_cast<int>(size_.x()); x++)
                {
                    double xp = position_.x() + ((size_.x() - x) - xCenter) * resolution_;
                    double yp = position_.y() + ((size_.y() - y) - yCenter) * resolution_;
                    double zp = zIndexStartHeight_ + z * resolution_;
                    pcl::PointXYZI p;
                    p.x = xp;
                    p.y = yp;
                    p.z = zp;
                    p.intensity = data_[z](x, y);
                    points.push_back(p);
                }
            }
        }
    }



} // namespace grid_map
