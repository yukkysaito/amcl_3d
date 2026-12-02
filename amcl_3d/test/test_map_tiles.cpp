#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "amcl_3d/map_tiles.hpp"

namespace amcl_3d
{
namespace
{
namespace fs = std::filesystem;

class MapTilesTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    directory_ =
      fs::temp_directory_path() /
      ("amcl_3d_map_tiles_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) +
       "_" + ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::create_directories(directory_);
    // 20 m tiles at (0, 0), (20, 0) and (100, 100), two points each
    for (const auto & [x, y] : {std::pair{0, 0}, std::pair{20, 0}, std::pair{100, 100}}) {
      PointCloud tile;
      tile.push_back(pcl::PointXYZ(x + 1.0f, y + 1.0f, 0.0f));
      tile.push_back(pcl::PointXYZ(x + 19.0f, y + 19.0f, 1.0f));
      pcl::io::savePCDFileBinary(file(x, y), tile);
    }
  }
  void TearDown() override { fs::remove_all(directory_); }

  std::string file(int x, int y) const
  {
    return (directory_ / ("tile_" + std::to_string(x) + "_" + std::to_string(y) + ".pcd")).string();
  }

  fs::path directory_;
};

TEST_F(MapTilesTest, ReadsTheBoundsFromTheTilesAndLoadsThoseNear)
{
  const MapTiles tiles(directory_.string(), "");
  ASSERT_EQ(tiles.tiles().size(), 3u);
  // bounds of the points: (1, 1)-(19, 19) for the first
  const auto near = tiles.near(Eigen::Vector2d(-5.0, 10.0), 10.0);
  ASSERT_EQ(near.size(), 1u);
  EXPECT_EQ(near[0].path, file(0, 0));
  EXPECT_EQ(tiles.near(Eigen::Vector2d(20.0, 10.0), 5.0).size(), 2u);
  EXPECT_EQ(MapTiles::load(tiles.near(Eigen::Vector2d(20.0, 10.0), 5.0))->size(), 4u);
  EXPECT_TRUE(tiles.near(Eigen::Vector2d(60.0, 60.0), 10.0).empty());
}

TEST_F(MapTilesTest, ReadsTheBoundsFromTheMetadata)
{
  const std::string metadata = (directory_ / "metadata.yaml").string();
  std::ofstream(metadata) << "x_resolution: 20\ny_resolution: 20\n"
                          << "tile_0_0.pcd: [0, 0]  # -> 0 < x < 20\n"
                          << "tile_100_100.pcd: [100, 100]\n";
  const MapTiles tiles(directory_.string(), metadata);
  ASSERT_EQ(tiles.tiles().size(), 2u);
  EXPECT_TRUE(tiles.tiles()[1].bounds.isApprox(
    Eigen::AlignedBox2d(Eigen::Vector2d(100, 100), Eigen::Vector2d(120, 120))));
  // the metadata bounds (0-20), not the points' (1-19)
  EXPECT_EQ(tiles.near(Eigen::Vector2d(-0.5, 10.0), 0.6).size(), 1u);
}

TEST_F(MapTilesTest, RejectsMissingTilesAndMetadata)
{
  EXPECT_THROW(
    MapTiles((directory_ / "none").string(), (directory_ / "none.yaml").string()),
    std::runtime_error);
  const std::string metadata = (directory_ / "metadata.yaml").string();
  std::ofstream(metadata) << "tile_0_0.pcd: [0, 0]\n";  // no resolution
  EXPECT_THROW(MapTiles(directory_.string(), metadata), std::runtime_error);
  fs::remove_all(directory_);
  fs::create_directories(directory_);
  EXPECT_THROW(MapTiles(directory_.string(), ""), std::runtime_error);
}

}  // namespace
}  // namespace amcl_3d
