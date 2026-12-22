#include "amcl_3d_core/pcd_io.hpp"

#include <array>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <type_traits>

namespace amcl_3d
{
std::vector<Eigen::Vector3d> readPcd(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("cannot read " + path);
  }
  std::vector<std::string> fields, types;
  std::vector<int> sizes, counts;
  size_t point_num = 0;
  std::string data;
  std::string line;
  while (data.empty() && std::getline(in, line)) {
    std::istringstream stream(line);
    std::string key, value;
    stream >> key;
    auto read_all = [&stream](auto & values) {
      typename std::decay_t<decltype(values)>::value_type v;
      while (stream >> v) {
        values.push_back(v);
      }
    };
    if (key == "FIELDS") {
      read_all(fields);
    } else if (key == "SIZE") {
      read_all(sizes);
    } else if (key == "TYPE") {
      read_all(types);
    } else if (key == "COUNT") {
      read_all(counts);
    } else if (key == "POINTS") {
      stream >> point_num;
    } else if (key == "DATA") {
      stream >> data;
    }
  }
  if (counts.empty()) {
    counts.assign(fields.size(), 1);
  }
  if (
    sizes.size() != fields.size() || types.size() != fields.size() ||
    counts.size() != fields.size()) {
    throw std::runtime_error("inconsistent PCD header: " + path);
  }
  // offset [bytes] and size of x, y, z; column for ascii
  std::array<int, 3> offset{-1, -1, -1}, size{0, 0, 0}, column{-1, -1, -1};
  int bytes = 0, columns = 0;
  for (size_t f = 0; f < fields.size(); ++f) {
    const int axis = fields[f] == "x" ? 0 : fields[f] == "y" ? 1 : fields[f] == "z" ? 2 : -1;
    if (axis >= 0) {
      if (types[f] != "F" || (sizes[f] != 4 && sizes[f] != 8)) {
        throw std::runtime_error("PCD " + fields[f] + " is not a float: " + path);
      }
      offset[axis] = bytes;
      size[axis] = sizes[f];
      column[axis] = columns;
    }
    bytes += sizes[f] * counts[f];
    columns += counts[f];
  }
  if (offset[0] < 0 || offset[1] < 0 || offset[2] < 0) {
    throw std::runtime_error("PCD without x, y, z: " + path);
  }
  std::vector<Eigen::Vector3d> points;
  points.reserve(point_num);
  if (data == "binary") {
    std::vector<char> buffer(point_num * static_cast<size_t>(bytes));
    in.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    if (static_cast<size_t>(in.gcount()) != buffer.size()) {
      throw std::runtime_error("truncated PCD: " + path);
    }
    for (size_t i = 0; i < point_num; ++i) {
      const char * point = buffer.data() + i * static_cast<size_t>(bytes);
      Eigen::Vector3d p;
      for (int axis = 0; axis < 3; ++axis) {
        if (size[axis] == 4) {
          float v;
          std::memcpy(&v, point + offset[axis], sizeof(v));
          p(axis) = v;
        } else {
          std::memcpy(&p(axis), point + offset[axis], sizeof(double));
        }
      }
      points.push_back(p);
    }
  } else if (data == "ascii") {
    std::vector<double> values(static_cast<size_t>(columns));
    while (points.size() < point_num && std::getline(in, line)) {
      std::istringstream stream(line);
      for (double & v : values) {
        stream >> v;
      }
      points.emplace_back(values[column[0]], values[column[1]], values[column[2]]);
    }
  } else {
    throw std::runtime_error("unsupported PCD DATA " + data + " (ascii or binary): " + path);
  }
  return points;
}

void writePcd(const std::string & path, const std::vector<Eigen::Vector3d> & points)
{
  std::vector<float> values;
  values.reserve(points.size() * 3);
  for (const auto & p : points) {
    values.push_back(static_cast<float>(p.x()));
    values.push_back(static_cast<float>(p.y()));
    values.push_back(static_cast<float>(p.z()));
  }
  std::ofstream file(path, std::ios::binary);
  file << "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n"
       << "TYPE F F F\nCOUNT 1 1 1\nWIDTH " << points.size() << "\nHEIGHT 1\n"
       << "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << points.size() << "\nDATA binary\n";
  file.write(
    reinterpret_cast<const char *>(values.data()),
    static_cast<std::streamsize>(values.size() * sizeof(float)));
  if (!file) {
    throw std::runtime_error("cannot write " + path);
  }
}

}  // namespace amcl_3d
