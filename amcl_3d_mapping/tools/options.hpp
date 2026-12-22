// The values of the tools' key=value options: a value they cannot read throws
// std::invalid_argument naming the option, rather than falling back to a default. And the check of
// their output files.
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <initializer_list>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace amcl_3d
{
namespace mapping
{
namespace options
{
/// Throws std::runtime_error if `stream` (writing `path`) failed.
inline void checkWritten(std::ostream & stream, const std::string & path)
{
  stream.flush();
  if (!stream) {
    throw std::runtime_error("cannot write " + path);
  }
}

/// true or false.
inline bool parseBool(const std::string & key, const std::string & value)
{
  if (value == "true") {
    return true;
  }
  if (value == "false") {
    return false;
  }
  throw std::invalid_argument(key + " must be true or false: " + value);
}

/// A number, all of `value`.
inline double parseDouble(const std::string & key, const std::string & value)
{
  size_t end = 0;
  double number = 0.0;
  try {
    number = std::stod(value, &end);
  } catch (const std::exception &) {
    end = 0;
  }
  if (end == 0 || end != value.size()) {
    throw std::invalid_argument(key + " must be a number: " + value);
  }
  return number;
}

/// A non-negative integer, all of `value`.
inline size_t parseCount(const std::string & key, const std::string & value)
{
  size_t end = 0;
  unsigned long long number = 0;
  try {
    number = value.empty() || value[0] == '-' ? 0 : std::stoull(value, &end);
  } catch (const std::exception &) {
    end = 0;
  }
  if (end == 0 || end != value.size()) {
    throw std::invalid_argument(key + " must be a non-negative integer: " + value);
  }
  return static_cast<size_t>(number);
}

/// x,y,z.
inline Eigen::Vector3d parseVector(const std::string & key, const std::string & value)
{
  Eigen::Vector3d v;
  std::stringstream stream(value);
  std::string field;
  for (int i = 0; i < 3; ++i) {
    if (!std::getline(stream, field, ',')) {
      throw std::invalid_argument(key + " must be x,y,z: " + value);
    }
    v[i] = parseDouble(key, field);
  }
  if (std::getline(stream, field, ',')) {
    throw std::invalid_argument(key + " must be x,y,z: " + value);
  }
  return v;
}

/// One of `choices`.
inline std::string parseChoice(
  const std::string & key, const std::string & value, std::initializer_list<const char *> choices)
{
  std::string list;
  for (const char * choice : choices) {
    if (value == choice) {
      return value;
    }
    list += (list.empty() ? "" : " | ") + std::string(choice);
  }
  throw std::invalid_argument(key + " must be " + list + ": " + value);
}

}  // namespace options
}  // namespace mapping
}  // namespace amcl_3d
