#include "TruckScenes.h"
#include <fstream>
#include <iostream>
#include <chrono>
#include <algorithm>
#include <filesystem>
#include <sstream>
#include "lzf.h"
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace truckscenes
{

  namespace fs = std::filesystem;

  TruckScenes::TruckScenes(const std::string& version, const std::string& dataroot, bool verbose)
    : version_(version)
    , dataroot_(dataroot)
    , verbose_(verbose)
  {
    table_names_ = { "attribute",          "calibrated_sensor", "category", "ego_motion_cabin",
                     "ego_motion_chassis", "ego_pose",          "instance", "sample",
                     "sample_annotation",  "sample_data",       "scene",    "sensor",
                     "visibility",         "weather_annotation" };
  }

  bool TruckScenes::load()
  {
    auto start_time = std::chrono::high_resolution_clock::now();
    if (verbose_)
    {
      std::cout << "======\nLoading truckscenes tables for version " << version_ << "..." << std::endl;
    }

    try
    {
      attribute          = load_table("attribute");
      calibrated_sensor  = load_table("calibrated_sensor");
      category           = load_table("category");
      ego_motion_cabin   = load_table("ego_motion_cabin");
      ego_motion_chassis = load_table("ego_motion_chassis");
      ego_pose           = load_table("ego_pose");
      instance           = load_table("instance");
      sample             = load_table("sample");
      sample_annotation  = load_table("sample_annotation");
      sample_data        = load_table("sample_data");
      scene              = load_table("scene");
      sensor             = load_table("sensor");
      visibility         = load_table("visibility");
      weather_annotation = load_table("weather_annotation");
    }
    catch (const std::exception& e)
    {
      if (verbose_)
      {
        std::cerr << "Error loading tables: " << e.what() << std::endl;
      }
      return false;
    }

    if (verbose_)
    {
      std::cout << attribute.size() << " attribute," << std::endl;
      std::cout << calibrated_sensor.size() << " calibrated_sensor," << std::endl;
      std::cout << category.size() << " category," << std::endl;
      std::cout << ego_motion_cabin.size() << " ego_motion_cabin," << std::endl;
      std::cout << ego_motion_chassis.size() << " ego_motion_chassis," << std::endl;
      std::cout << ego_pose.size() << " ego_pose," << std::endl;
      std::cout << instance.size() << " instance," << std::endl;
      std::cout << sample.size() << " sample," << std::endl;
      std::cout << sample_annotation.size() << " sample_annotation," << std::endl;
      std::cout << sample_data.size() << " sample_data," << std::endl;
      std::cout << scene.size() << " scene," << std::endl;
      std::cout << sensor.size() << " sensor," << std::endl;
      std::cout << visibility.size() << " visibility," << std::endl;
      std::cout << weather_annotation.size() << " weather_annotation," << std::endl;

      auto                          end_time = std::chrono::high_resolution_clock::now();
      std::chrono::duration<double> diff     = end_time - start_time;
      std::cout << "Done loading in " << diff.count() << " seconds.\n======" << std::endl;
    }

    make_reverse_index();
    return true;
  }

  json TruckScenes::load_table(const std::string& table_name)
  {
    std::string table_path = fs::path(get_table_root()) / (table_name + ".json");

    if (table_name == "weather_annotation" && !fs::exists(table_path))
    {
      if (verbose_)
      {
        std::cout << "weather_annotations.json was not found." << std::endl;
      }
      return json::array();
    }

    std::ifstream f(table_path);
    if (!f.is_open())
    {
      throw std::runtime_error("Could not open table: " + table_path);
    }
    json j;
    f >> j;
    return j;
  }

  std::string TruckScenes::get_table_root() const
  {
    return fs::path(dataroot_) / version_;
  }

  void TruckScenes::make_reverse_index()
  {
    if (verbose_)
    {
      std::cout << "Reverse indexing ..." << std::endl;
    }
    auto start_time = std::chrono::high_resolution_clock::now();

    // 1. token -> index index mapping
    for (const auto& table_name : table_names_)
    {
      json* table_ptr = nullptr;
      if (table_name == "attribute")
        table_ptr = &attribute;
      else if (table_name == "calibrated_sensor")
        table_ptr = &calibrated_sensor;
      else if (table_name == "category")
        table_ptr = &category;
      else if (table_name == "ego_motion_cabin")
        table_ptr = &ego_motion_cabin;
      else if (table_name == "ego_motion_chassis")
        table_ptr = &ego_motion_chassis;
      else if (table_name == "ego_pose")
        table_ptr = &ego_pose;
      else if (table_name == "instance")
        table_ptr = &instance;
      else if (table_name == "sample")
        table_ptr = &sample;
      else if (table_name == "sample_annotation")
        table_ptr = &sample_annotation;
      else if (table_name == "sample_data")
        table_ptr = &sample_data;
      else if (table_name == "scene")
        table_ptr = &scene;
      else if (table_name == "sensor")
        table_ptr = &sensor;
      else if (table_name == "visibility")
        table_ptr = &visibility;
      else if (table_name == "weather_annotation")
        table_ptr = &weather_annotation;

      if (table_ptr)
      {
        for (int i = 0; i < (int)table_ptr->size(); ++i)
        {
          token2ind_[table_name][(*table_ptr)[i]["token"].get<std::string>()] = i;
        }
      }
    }

    // 1.5 Decorate records (New Phase 6)
    // Decorate sample_annotation with category_name
    for (auto& record : sample_annotation)
    {
      std::string instance_token = record["instance_token"].get<std::string>();
      const auto& inst           = get("instance", instance_token);
      const auto& cat            = get("category", inst["category_token"].get<std::string>());
      record["category_name"]    = cat["name"].get<std::string>();
    }

    // Decorate sample_data with sensor information
    for (auto& record : sample_data)
    {
      const auto& cs            = get("calibrated_sensor", record["calibrated_sensor_token"].get<std::string>());
      const auto& sensor_rec    = get("sensor", cs["sensor_token"].get<std::string>());
      record["sensor_modality"] = sensor_rec["modality"].get<std::string>();
      record["channel"]         = sensor_rec["channel"].get<std::string>();
    }

    // 2. timestamp -> token mapping for timestamped tables
    std::vector<std::string> ts_tables = { "ego_pose",
                                           "ego_motion_cabin",
                                           "ego_motion_chassis",
                                           "sample",
                                           "sample_data" };
    for (const auto& table_name : ts_tables)
    {
      json* table_ptr = nullptr;
      if (table_name == "ego_pose")
        table_ptr = &ego_pose;
      else if (table_name == "ego_motion_cabin")
        table_ptr = &ego_motion_cabin;
      else if (table_name == "ego_motion_chassis")
        table_ptr = &ego_motion_chassis;
      else if (table_name == "sample")
        table_ptr = &sample;
      else if (table_name == "sample_data")
        table_ptr = &sample_data;

      if (table_ptr)
      {
        for (const auto& elem : *table_ptr)
        {
          timestamp2token_[table_name].push_back(
            { elem["timestamp"].get<uint64_t>(), elem["token"].get<std::string>() });
        }
        // Sort by timestamp
        std::sort(
          timestamp2token_[table_name].begin(),
          timestamp2token_[table_name].end(),
          [](const auto& a, const auto& b) { return a.first < b.first; });
      }
    }

    // 3. Add shortcuts to sample records (data and anns)
    for (auto& s : sample)
    {
      s["data"] = json::object();
      s["anns"] = json::array();
    }

    for (const auto& sd : sample_data)
    {
      if (sd.contains("sample_token") && sd["is_key_frame"].get<bool>())
      {
        std::string s_token = sd["sample_token"].get<std::string>();
        int         idx     = getind("sample", s_token);
        if (idx != -1)
        {
          const auto& cs               = get("calibrated_sensor", sd["calibrated_sensor_token"].get<std::string>());
          const auto& sensor_rec       = get("sensor", cs["sensor_token"].get<std::string>());
          std::string channel          = sensor_rec["channel"].get<std::string>();
          sample[idx]["data"][channel] = sd["token"].get<std::string>();

          // Add ego_pose_token for convenience
          sample[idx]["ego_pose_token"] = sd["ego_pose_token"].get<std::string>();
        }
      }
    }

    for (const auto& sa : sample_annotation)
    {
      if (sa.contains("sample_token"))
      {
        std::string s_token = sa["sample_token"].get<std::string>();
        int         idx     = getind("sample", s_token);
        if (idx != -1)
        {
          sample[idx]["anns"].push_back(sa["token"].get<std::string>());
        }
      }
    }

    if (verbose_)
    {
      auto                          end_time = std::chrono::high_resolution_clock::now();
      std::chrono::duration<double> diff     = end_time - start_time;
      std::cout << "Done reverse indexing in " << diff.count() << " seconds.\n======" << std::endl;
    }
  }

  json TruckScenes::get(const std::string& table_name, const std::string& token) const
  {
    int         ind       = getind(table_name, token);
    const json* table_ptr = nullptr;
    if (table_name == "attribute")
      table_ptr = &attribute;
    else if (table_name == "calibrated_sensor")
      table_ptr = &calibrated_sensor;
    else if (table_name == "category")
      table_ptr = &category;
    else if (table_name == "ego_motion_cabin")
      table_ptr = &ego_motion_cabin;
    else if (table_name == "ego_motion_chassis")
      table_ptr = &ego_motion_chassis;
    else if (table_name == "ego_pose")
      table_ptr = &ego_pose;
    else if (table_name == "instance")
      table_ptr = &instance;
    else if (table_name == "sample")
      table_ptr = &sample;
    else if (table_name == "sample_annotation")
      table_ptr = &sample_annotation;
    else if (table_name == "sample_data")
      table_ptr = &sample_data;
    else if (table_name == "scene")
      table_ptr = &scene;
    else if (table_name == "sensor")
      table_ptr = &sensor;
    else if (table_name == "visibility")
      table_ptr = &visibility;
    else if (table_name == "weather_annotation")
      table_ptr = &weather_annotation;

    if (table_ptr && ind >= 0 && ind < (int)table_ptr->size())
    {
      return (*table_ptr)[ind];
    }
    return json();
  }

  int TruckScenes::getind(const std::string& table_name, const std::string& token) const
  {
    auto it_table = token2ind_.find(table_name);
    if (it_table != token2ind_.end())
    {
      auto it_token = it_table->second.find(token);
      if (it_token != it_table->second.end())
      {
        return it_token->second;
      }
    }
    return -1;
  }

  json TruckScenes::getclosest(const std::string& table_name, uint64_t timestamp) const
  {
    auto it_table = timestamp2token_.find(table_name);
    if (it_table == timestamp2token_.end())
    {
      return json();
    }

    const auto& ts_list = it_table->second;
    if (ts_list.empty())
      return json();

    // Binary search for the closest timestamp
    auto it = std::lower_bound(
      ts_list.begin(),
      ts_list.end(),
      std::pair<uint64_t, std::string>{ timestamp, "" },
      [](const auto& a, const auto& b) { return a.first < b.first; });

    if (it == ts_list.end())
    {
      return get(table_name, ts_list.back().second);
    }
    if (it == ts_list.begin())
    {
      return get(table_name, ts_list.front().second);
    }

    // Compare with previous element to find the truly closest
    auto prev_it = std::prev(it);
    if (timestamp - prev_it->first < it->first - timestamp)
    {
      return get(table_name, prev_it->second);
    }
    else
    {
      return get(table_name, it->second);
    }
  }

  std::string TruckScenes::resolve_path(const std::string& relative_path) const
  {
    return fs::path(dataroot_) / relative_path;
  }

  std::vector<uint8_t> TruckScenes::read_file(const std::string& path)
  {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file)
      return {};
    std::streamsize size = file.tellg();
    if (size <= 0 || size > 100 * 1024 * 1024)
      return {}; // 100MB Limit
    file.seekg(0, std::ios::beg);
    std::vector<uint8_t> buffer(size);
    if (file.read((char*)buffer.data(), size))
      return buffer;
    return {};
  }

  std::vector<uint8_t> TruckScenes::read_pcd(const std::string& path)
  {
    std::ifstream file(path, std::ios::binary);
    if (!file)
      return {};

    std::string      line, format = "ascii";
    size_t           num_points = 0;
    std::vector<int> f_sizes;
    std::vector<int> f_counts;

    while (std::getline(file, line))
    {
      if (line.empty())
        continue;
      std::stringstream ss(line);
      std::string       tag;
      ss >> tag;
      if (tag == "DATA")
      {
        ss >> format;
        break;
      }
      if (tag == "POINTS")
      {
        ss >> num_points;
      }
      if (tag == "SIZE")
      {
        int s;
        while (ss >> s)
          f_sizes.push_back(s);
      }
      if (tag == "COUNT")
      {
        int c;
        while (ss >> c)
          f_counts.push_back(c);
      }
    }

    size_t stride = 0;
    for (size_t i = 0; i < f_sizes.size(); ++i)
      stride += f_sizes[i] * (f_counts.empty() ? 1 : f_counts[i]);
    if (stride == 0 || num_points == 0 || num_points > 1000000)
      return {};

    try
    {
      if (format == "binary")
      {
        size_t               data_size = num_points * stride;
        std::vector<uint8_t> data(data_size);
        file.read((char*)data.data(), data_size);
        if (file.gcount() < (std::streamsize)data_size)
          return {};
        return data;
      }
      if (format == "binary_compressed")
      {
        uint32_t c_size = 0, u_size = 0;
        file.read((char*)&c_size, 4);
        file.read((char*)&u_size, 4);
        if (c_size == 0 || u_size == 0 || u_size > 50 * 1024 * 1024)
          return {};

        std::vector<uint8_t> c_buf(c_size), u_buf(u_size);
        file.read((char*)c_buf.data(), c_size);
        if (
          lzf::decompress(c_buf.data(), (unsigned int)c_size, u_buf.data(), (unsigned int)u_size)
          != (unsigned int)u_size)
          return {};

        // Re-interleave Planar to Row-Major
        std::vector<uint8_t> out(u_size);
        std::vector<size_t>  p_offsets;
        size_t               curr = 0;
        for (size_t f = 0; f < f_sizes.size(); ++f)
        {
          p_offsets.push_back(curr);
          curr += (size_t)f_sizes[f] * (f_counts.empty() ? 1 : (size_t)f_counts[f]) * num_points;
        }

        if (curr > u_size)
          return {};

        size_t out_ptr = 0;
        for (size_t i = 0; i < num_points; ++i)
        {
          for (size_t f = 0; f < f_sizes.size(); ++f)
          {
            size_t f_bytes = (size_t)f_sizes[f] * (f_counts.empty() ? 1 : (size_t)f_counts[f]);
            size_t in_off  = p_offsets[f] + (i * f_bytes);
            if (in_off + f_bytes <= u_size && out_ptr + f_bytes <= u_size)
            {
              memcpy(&out[out_ptr], &u_buf[in_off], f_bytes);
              out_ptr += f_bytes;
            }
          }
        }
        return out;
      }
    }
    catch (...)
    {
    }
    return {};
  }

  std::vector<std::string> TruckScenes::field2token(
    const std::string& table_name,
    const std::string& field,
    const json&        query) const
  {
    std::vector<std::string> matches;
    const json*              table_ptr = nullptr;
    if (table_name == "attribute")
      table_ptr = &attribute;
    else if (table_name == "calibrated_sensor")
      table_ptr = &calibrated_sensor;
    else if (table_name == "category")
      table_ptr = &category;
    else if (table_name == "ego_motion_cabin")
      table_ptr = &ego_motion_cabin;
    else if (table_name == "ego_motion_chassis")
      table_ptr = &ego_motion_chassis;
    else if (table_name == "ego_pose")
      table_ptr = &ego_pose;
    else if (table_name == "instance")
      table_ptr = &instance;
    else if (table_name == "sample")
      table_ptr = &sample;
    else if (table_name == "sample_annotation")
      table_ptr = &sample_annotation;
    else if (table_name == "sample_data")
      table_ptr = &sample_data;
    else if (table_name == "scene")
      table_ptr = &scene;
    else if (table_name == "sensor")
      table_ptr = &sensor;
    else if (table_name == "visibility")
      table_ptr = &visibility;
    else if (table_name == "weather_annotation")
      table_ptr = &weather_annotation;

    if (table_ptr)
    {
      for (const auto& member : *table_ptr)
      {
        if (member.contains(field) && member[field] == query)
        {
          matches.push_back(member["token"].get<std::string>());
        }
      }
    }
    return matches;
  }

  Box TruckScenes::get_box(const std::string& sample_annotation_token) const
  {
    const auto& record = get("sample_annotation", sample_annotation_token);

    std::vector<double> center = { record["translation"][0].get<double>(),
                                   record["translation"][1].get<double>(),
                                   record["translation"][2].get<double>() };

    std::vector<double> size = { record["size"][0].get<double>(),
                                 record["size"][1].get<double>(),
                                 record["size"][2].get<double>() };

    // Quaternion in JSON is [w, x, y, z]
    Eigen::Quaterniond orientation(
      record["rotation"][0].get<double>(),
      record["rotation"][1].get<double>(),
      record["rotation"][2].get<double>(),
      record["rotation"][3].get<double>());

    return Box(
      center,
      size,
      orientation,
      record.contains("category_name") ? record["category_name"].get<std::string>() : "",
      record["token"].get<std::string>());
  }

  std::vector<Box> TruckScenes::get_boxes(const std::string& sample_data_token) const
  {
    const auto& sd                 = get("sample_data", sample_data_token);
    const auto& curr_sample_record = get("sample", sd["sample_token"].get<std::string>());

    if (curr_sample_record["prev"] == "" || sd["is_key_frame"].get<bool>())
    {
      std::vector<Box> boxes;
      for (const auto& ann_token : curr_sample_record["anns"])
      {
        boxes.push_back(get_box(ann_token.get<std::string>()));
      }
      return boxes;
    }
    else
    {
      const auto& prev_sample_record = get("sample", curr_sample_record["prev"].get<std::string>());

      std::vector<json> curr_ann_recs;
      for (const auto& token : curr_sample_record["anns"])
      {
        curr_ann_recs.push_back(get("sample_annotation", token.get<std::string>()));
      }

      std::vector<json> prev_ann_recs;
      for (const auto& token : prev_sample_record["anns"])
      {
        prev_ann_recs.push_back(get("sample_annotation", token.get<std::string>()));
      }

      // Maps instance tokens to prev_ann records
      std::unordered_map<std::string, json> prev_inst_map;
      for (const auto& entry : prev_ann_recs)
      {
        prev_inst_map[entry["instance_token"].get<std::string>()] = entry;
      }

      uint64_t t0 = prev_sample_record["timestamp"].get<uint64_t>();
      uint64_t t1 = curr_sample_record["timestamp"].get<uint64_t>();
      uint64_t t  = sd["timestamp"].get<uint64_t>();

      // Ensure t0 < t < t1
      t = std::max(t0, std::min(t1, t));

      double ratio = (double)(t - t0) / (double)(t1 - t0);

      std::vector<Box> boxes;
      for (const auto& curr_ann_rec : curr_ann_recs)
      {
        std::string inst_token = curr_ann_rec["instance_token"].get<std::string>();
        if (prev_inst_map.count(inst_token))
        {
          const auto& prev_ann_rec = prev_inst_map[inst_token];

          // Interpolate center
          std::vector<double> center(3);
          for (int i = 0; i < 3; ++i)
          {
            double c0 = prev_ann_rec["translation"][i].get<double>();
            double c1 = curr_ann_rec["translation"][i].get<double>();
            center[i] = c0 + ratio * (c1 - c0);
          }

          // Interpolate orientation (SLERP)
          Eigen::Quaterniond q0(
            prev_ann_rec["rotation"][0].get<double>(),
            prev_ann_rec["rotation"][1].get<double>(),
            prev_ann_rec["rotation"][2].get<double>(),
            prev_ann_rec["rotation"][3].get<double>());
          Eigen::Quaterniond q1(
            curr_ann_rec["rotation"][0].get<double>(),
            curr_ann_rec["rotation"][1].get<double>(),
            curr_ann_rec["rotation"][2].get<double>(),
            curr_ann_rec["rotation"][3].get<double>());

          Eigen::Quaterniond rotation = q0.slerp(ratio, q1);

          std::vector<double> size = { curr_ann_rec["size"][0].get<double>(),
                                       curr_ann_rec["size"][1].get<double>(),
                                       curr_ann_rec["size"][2].get<double>() };

          boxes.emplace_back(
            center,
            size,
            rotation,
            curr_ann_rec.contains("category_name") ? curr_ann_rec["category_name"].get<std::string>() : "",
            curr_ann_rec["token"].get<std::string>());
        }
        else
        {
          boxes.push_back(get_box(curr_ann_rec["token"].get<std::string>()));
        }
      }
      return boxes;
    }
  }

  std::vector<Box> TruckScenes::boxes_to_sensor(
    const std::vector<Box>& boxes,
    const json&             pose_record,
    const json&             cs_record) const
  {
    std::vector<Box> boxes_out = boxes;

    // Ego Pose
    Eigen::Vector3d ego_translation(
      pose_record["translation"][0].get<double>(),
      pose_record["translation"][1].get<double>(),
      pose_record["translation"][2].get<double>());
    Eigen::Quaterniond ego_rotation(
      pose_record["rotation"][0].get<double>(),
      pose_record["rotation"][1].get<double>(),
      pose_record["rotation"][2].get<double>(),
      pose_record["rotation"][3].get<double>());

    // Calibrated Sensor
    Eigen::Vector3d cs_translation(
      cs_record["translation"][0].get<double>(),
      cs_record["translation"][1].get<double>(),
      cs_record["translation"][2].get<double>());
    Eigen::Quaterniond cs_rotation(
      cs_record["rotation"][0].get<double>(),
      cs_record["rotation"][1].get<double>(),
      cs_record["rotation"][2].get<double>(),
      cs_record["rotation"][3].get<double>());

    for (auto& box : boxes_out)
    {
      // 1. Map to Ego Vehicle (Relative to Global)
      box.translate(-ego_translation);
      box.rotate(ego_rotation.inverse());

      // 2. Map to Sensor (Relative to Ego)
      box.translate(-cs_translation);
      box.rotate(cs_rotation.inverse());
    }

    return boxes_out;
  }

} // namespace truckscenes
