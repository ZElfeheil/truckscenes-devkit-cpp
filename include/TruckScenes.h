#pragma once

#include <string>
#include <vector>
#include <map>
#include "Geometry.h"
#include <unordered_map>
#include <nlohmann/json.hpp>
#include <optional>

namespace truckscenes
{

  using json = nlohmann::json;

  /**
   * C++ Replica of the official truckscenes-devkit Database class.
   */
  class TruckScenes
  {
    public:
      TruckScenes(
        const std::string& version  = "v1.0-mini",
        const std::string& dataroot = "/data/man-truckscenes",
        bool               verbose  = true);

      bool load();

      /**
       * Returns a record from a table given its token.
       */
      json get(const std::string& table_name, const std::string& token) const;

      /**
       * Returns the index of a record in a table given its token.
       */
      int getind(const std::string& table_name, const std::string& token) const;

      /**
       * Returns the element with the closest timestamp.
       */
      json getclosest(const std::string& table_name, uint64_t timestamp) const;

      /**
       * Queries records for a certain field value and returns matching tokens.
       */
      std::vector<std::string> field2token(const std::string& table_name, const std::string& field, const json& query)
        const;

      /**
       * Instantiates a Box class from a sample annotation record.
       */
      Box get_box(const std::string& sample_annotation_token) const;

      /**
       * Instantiates Boxes for all annotation for a particular sample_data record.
       */
      std::vector<Box> get_boxes(const std::string& sample_data_token) const;

      /**
       * Map boxes from global coordinates to the vehicle's sensor coordinate system.
       */
      std::vector<Box> boxes_to_sensor(const std::vector<Box>& boxes, const json& pose_record, const json& cs_record)
        const;

      // Table Accessors (Mirroring Python members)
      json attribute;
      json calibrated_sensor;
      json category;
      json ego_motion_cabin;
      json ego_motion_chassis;
      json ego_pose;
      json instance;
      json sample;
      json sample_annotation;
      json sample_data;
      json scene;
      json sensor;
      json visibility;
      json weather_annotation;

      // Helper to resolve paths to data files
      std::string resolve_path(const std::string& relative_path) const;

      // Static file reading helpers
      static std::vector<uint8_t> read_file(const std::string& path);
      static std::vector<uint8_t> read_pcd(const std::string& path);

    private:
      std::string              version_;
      std::string              dataroot_;
      bool                     verbose_;
      std::vector<std::string> table_names_;

      // token -> index mapping for each table
      std::unordered_map<std::string, std::unordered_map<std::string, int> > token2ind_;

      // timestamp -> token mapping for timestamped tables (sorted)
      std::unordered_map<std::string, std::vector<std::pair<uint64_t, std::string> > > timestamp2token_;

      void        make_reverse_index();
      json        load_table(const std::string& table_name);
      std::string get_table_root() const;
  };

} // namespace truckscenes
