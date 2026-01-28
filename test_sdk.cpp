#include "TruckScenes.h"
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <filesystem>

using namespace truckscenes;

int main()
{
  try
  {
    std::cout << "Starting Integrated Sensor Fusion Split-View Test..." << std::endl;

    const char* dataroot_env = std::getenv("TRUCKSCENES_DATAROOT");
    const char* version_env  = std::getenv("TRUCKSCENES_VERSION");

    std::string dataroot = dataroot_env ? dataroot_env : "data/man-truckscenes";
    std::string version  = version_env ? version_env : "v1.1-mini";

    TruckScenes ts(version, dataroot, true);
    if (!ts.load())
      return 1;

    std::cout << "\n--- Real-time Split-View Streaming ---\n";
    std::string cam_channel = "CAMERA_LEFT_FRONT";

    // Load car icon (optional - place car_icon.png in assets/ folder)
    std::string icon_path = "assets/car_icon.png";
    cv::Mat     car_icon  = cv::imread(icon_path, cv::IMREAD_UNCHANGED);
    if (car_icon.empty())
      std::cout << "Note: Car icon not found at " << icon_path << " (optional)" << std::endl;

    for (size_t i = 0; i < ts.sample.size(); ++i)
    {
      const auto& s   = ts.sample[i];
      const auto& ego = ts.get("ego_pose", s["ego_pose_token"].get<std::string>());

      if (!s["data"].contains(cam_channel))
        continue;

      std::string sd_token = s["data"][cam_channel].get<std::string>();
      const auto& sd       = ts.get("sample_data", sd_token);
      std::string img_path = ts.resolve_path(sd["filename"].get<std::string>());

      cv::Mat cam_img = cv::imread(img_path);

      if (!cam_img.empty())
      {
        int   bev_size  = 400; // Smaller panels for 2x2 grid
        float bev_range = 25.0f; // Wider range for side views
        float scale     = bev_size / (2.0f * bev_range);

        const auto& cs        = ts.get("calibrated_sensor", sd["calibrated_sensor_token"].get<std::string>());
        auto        intrinsic = cs["camera_intrinsic"];
        auto        cam_boxes = ts.boxes_to_sensor(ts.get_boxes(sd_token), ego, cs);

        // Get boxes in Ego vehicle frame for BEV projection
        json ego_cs;
        ego_cs["translation"] = { 0, 0, 0 };
        ego_cs["rotation"]    = { 1, 0, 0, 0 };
        auto bev_boxes        = ts.boxes_to_sensor(ts.get_boxes(sd_token), ego, ego_cs);

        Eigen::Vector3d    cs_trans(cs["translation"][0], cs["translation"][1], cs["translation"][2]);
        Eigen::Quaterniond cs_rot(cs["rotation"][0], cs["rotation"][1], cs["rotation"][2], cs["rotation"][3]);
        Eigen::Quaterniond cs_rot_inv = cs_rot.inverse();

        // BEV Generation Helper
        auto get_bev =
          [&](const std::vector<std::string>& sensor_channels, const std::string& title, bool is_radar = false)
        {
          // Use White Background like Python devkit
          cv::Mat bev = cv::Mat(bev_size, bev_size, CV_8UC3, cv::Scalar(255, 255, 255));

          // Draw Ego Truck (Origin is the Rear Axle of the Tractor)
          int t_w           = 2.5f * scale; // Truck width
          int tractor_front = 4.5f * scale;
          int tractor_back  = 2.0f * scale;
          // Draw Tractor
          cv::rectangle(
            bev,
            cv::Point(bev_size / 2 - t_w / 2, bev_size / 2 - tractor_front),
            cv::Point(bev_size / 2 + t_w / 2, bev_size / 2 + tractor_back),
            cv::Scalar(40, 40, 40),
            -1);

          // Highlight Cab Front
          cv::line(
            bev,
            cv::Point(bev_size / 2 - t_w / 2, bev_size / 2 - tractor_front),
            cv::Point(bev_size / 2 + t_w / 2, bev_size / 2 - tractor_front),
            cv::Scalar(0, 0, 255),
            2);

          // Project Sensors
          for (const auto& chan : sensor_channels)
          {
            if (!s["data"].contains(chan))
              continue;
            const auto& m_sd   = ts.get("sample_data", s["data"][chan].get<std::string>());
            std::string m_path = ts.resolve_path(m_sd["filename"].get<std::string>());
            auto        pcd    = ts.read_pcd(m_path);
            if (pcd.empty())
              continue;

            const float*       pts  = reinterpret_cast<const float*>(pcd.data());
            const auto&        m_cs = ts.get("calibrated_sensor", m_sd["calibrated_sensor_token"].get<std::string>());
            Eigen::Vector3d    mt(m_cs["translation"][0], m_cs["translation"][1], m_cs["translation"][2]);
            Eigen::Quaterniond mr(m_cs["rotation"][0], m_cs["rotation"][1], m_cs["rotation"][2], m_cs["rotation"][3]);

            bool   is_lidar_chan = (chan.find("LIDAR") != std::string::npos);
            size_t stride        = is_lidar_chan ? 5 : 18;
            for (size_t p = 0; p < (pcd.size() / (sizeof(float) * stride)); p += (is_lidar_chan ? 20 : 1))
            {
              Eigen::Vector3d pl(pts[p * stride], pts[p * stride + 1], pts[p * stride + 2]);
              Eigen::Vector3d pe = mr * pl + mt; // Ego frame

              int bx = bev_size / 2 - pe.y() * scale;
              int by = bev_size / 2 - pe.x() * scale;
              if (bx >= 0 && bx < bev_size && by >= 0 && by < bev_size)
              {
                if (is_lidar_chan)
                {
                  bev.at<cv::Vec3b>(by, bx) = cv::Vec3b(100, 30, 80);
                }
                else
                {
                  bev.at<cv::Vec3b>(by, bx) = cv::Vec3b(150, 150, 0);
                }
              }
            }
          }

          // Draw Annotation Boxes in BEV (Using Ego-frame boxes)
          static bool first_frame = true;
          if (first_frame && title.find("Full") != std::string::npos)
          {
            std::cout << "\nDEBUG: BEV Box Centers (Ego Frame)\n";
            for (size_t k = 0; k < std::min(bev_boxes.size(), (size_t)5); ++k)
            {
              auto c = bev_boxes[k].center();
              std::cout << "Box " << k << ": X=" << c.x() << " Y=" << c.y() << " Z=" << c.z()
                        << " Cat: " << bev_boxes[k].name() << "\n";
            }
            first_frame = false;
          }

          for (const auto& box : bev_boxes)
          {
            auto                   corners = box.get_corners();
            std::vector<cv::Point> box_pts;
            // Project only bottom 4 corners for BEV
            for (int k = 0; k < 4; ++k)
            {
              box_pts.push_back(
                cv::Point(bev_size / 2 - corners[k].y() * scale, bev_size / 2 - corners[k].x() * scale));
            }
            std::vector<std::vector<cv::Point> > contours = { box_pts };
            cv::polylines(bev, contours, true, cv::Scalar(0, 165, 255), 2); // Orange boxes
          }

          cv::putText(bev, title, cv::Point(10, 25), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(50, 50, 50), 2);
          return bev;
        };

        // 1. Draw 3D Boxes in Camera View (Using Camera-frame boxes)
        for (const auto& box : cam_boxes)
        {
          auto                   corners = box.get_corners();
          std::vector<cv::Point> img_pts;
          bool                   all_front = true;
          for (const auto& c : corners)
          {
            if (c.z() <= 0)
            {
              all_front = false;
              break;
            }
            img_pts.push_back(cv::Point(
              (intrinsic[0][0].get<double>() * c.x() / c.z()) + intrinsic[0][2].get<double>(),
              (intrinsic[1][1].get<double>() * c.y() / c.z()) + intrinsic[1][2].get<double>()));
          }
          if (all_front)
          {
            for (int k = 0; k < 4; ++k)
            {
              cv::line(cam_img, img_pts[k], img_pts[(k + 1) % 4], cv::Scalar(0, 255, 0), 2);
              cv::line(cam_img, img_pts[k + 4], img_pts[((k + 1) % 4) + 4], cv::Scalar(0, 255, 0), 2);
              cv::line(cam_img, img_pts[k], img_pts[k + 4], cv::Scalar(0, 255, 0), 2);
            }
          }
        }


        // 2. Generate Specialist Views
        std::vector<std::string> all_sensors = { "LIDAR_TOP_FRONT",  "LIDAR_LEFT",        "LIDAR_RIGHT",
                                                 "LIDAR_TOP_LEFT",   "LIDAR_TOP_RIGHT",   "RADAR_FRONT",
                                                 "RADAR_FRONT_LEFT", "RADAR_FRONT_RIGHT", "RADAR_REAR_LEFT",
                                                 "RADAR_REAR_RIGHT", "RADAR_LEFT_FRONT",  "RADAR_LEFT_SIDE",
                                                 "RADAR_LEFT_BACK",  "RADAR_RIGHT_FRONT", "RADAR_RIGHT_SIDE",
                                                 "RADAR_RIGHT_BACK" };

        std::vector<std::string> radar_sensors, lidar_sensors;
        for (const auto& s : all_sensors)
        {
          if (s.find("RADAR") != std::string::npos)
            radar_sensors.push_back(s);
          else
            lidar_sensors.push_back(s);
        }

        cv::Mat bev_full  = get_bev(all_sensors, "Full Fusion BEV");
        cv::Mat bev_radar = get_bev(radar_sensors, "Fused RADARs", true);
        cv::Mat bev_lidar = get_bev(lidar_sensors, "Fused LIDARs");

        // UI Layout (2x2)
        cv::resize(cam_img, cam_img, cv::Size(bev_size, bev_size));
        cv::Mat top_row, bottom_row, dashboard;
        cv::hconcat(cam_img, bev_full, top_row);
        cv::hconcat(bev_radar, bev_lidar, bottom_row);
        cv::vconcat(top_row, bottom_row, dashboard);

        cv::imshow("TruckScenes Multi-View SDK (Devkit Style)", dashboard);
        if (cv::waitKey(1) >= 0)
          break;
      }
      std::cout << "\r[Frame " << std::setw(3) << i << "] Timestamp: " << s["timestamp"] << std::flush;
    }

    cv::destroyAllWindows();
    std::cout << "\nDone." << std::endl;
  }
  catch (const std::exception& e)
  {
    std::cerr << "Exception: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
