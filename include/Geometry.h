#pragma once

#include <vector>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace truckscenes
{

  class Box
  {
    public:
      Box(
        const std::vector<double>& center,
        const std::vector<double>& size,
        const Eigen::Quaterniond&  orientation,
        const std::string&         name  = "",
        const std::string&         token = "")
        : center_(center[0], center[1], center[2])
        , size_(size[0], size[1], size[2])
        , orientation_(orientation)
        , name_(name)
        , token_(token)
      {
      }

      void translate(const Eigen::Vector3d& x)
      {
        center_ += x;
      }

      void rotate(const Eigen::Quaterniond& quaternion)
      {
        center_      = quaternion * center_;
        orientation_ = quaternion * orientation_;
      }

      std::vector<Eigen::Vector3d> get_corners() const
      {
        std::vector<Eigen::Vector3d> corners;
        double                       w = size_[0] / 2.0; // Width (Y)
        double                       l = size_[1] / 2.0; // Length (X)
        double                       h = size_[2] / 2.0; // Height (Z)

        // nuScenes/TruckScenes: X is Forward (Length), Y is Left (Width), Z is Up (Height)
        std::vector<Eigen::Vector3d> template_corners = { { l, w, -h }, { l, -w, -h }, { -l, -w, -h }, { -l, w, -h },
                                                          { l, w, h },  { l, -w, h },  { -l, -w, h },  { -l, w, h } };

        for (const auto& tc : template_corners)
        {
          corners.push_back(center_ + (orientation_ * tc));
        }
        return corners;
      }

      Eigen::Vector3d center() const
      {
        return center_;
      }
      Eigen::Vector3d size() const
      {
        return size_;
      }
      Eigen::Quaterniond orientation() const
      {
        return orientation_;
      }
      std::string name() const
      {
        return name_;
      }
      std::string token() const
      {
        return token_;
      }

    private:
      Eigen::Vector3d    center_;
      Eigen::Vector3d    size_; // width, length, height
      Eigen::Quaterniond orientation_;
      std::string        name_;
      std::string        token_;
  };

} // namespace truckscenes
