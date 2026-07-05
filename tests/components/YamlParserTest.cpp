#include <drone_mapper/io/YamlParser.h>

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>

// Component tests for YamlParser - specifically loadComposition and the
// nested-file resolution rules it implements. Not one of the assignment's
// mandatory gtest filter names, but nothing else in the suite exercised this
// layer at all before the review that added this file: the crash bug fixed
// alongside it (main() had no try/catch around loadComposition) was
// completely invisible to the existing tests for exactly that reason.

namespace drone_mapper::io {
namespace {

std::filesystem::path freshWorkDir(const std::string& test_name) {
    const auto dir = std::filesystem::temp_directory_path() / "drone_mapper_yaml_parser_test" / test_name;
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    return dir;
}

void writeFile(const std::filesystem::path& path, const std::string& contents) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream f(path);
    f << contents;
}

std::string droneYaml() {
    return "drone_config:\n"
           "  dimensions_cm: 10\n"
           "  max_rotate_deg: 45\n"
           "  max_advance_cm: 30\n"
           "  max_elevate_cm: 20\n";
}

std::string lidarYaml() {
    return "lidar_config:\n"
           "  z_min_cm: 20\n"
           "  z_max_cm: 100\n"
           "  d_cm: 2.5\n"
           "  fov_circles: 3\n";
}

std::string missionYaml() {
    return "mission_config:\n"
           "  max_steps: 500\n"
           "  boundaries:\n"
           "    x_boundary: {min_cm: 0, max_cm: 100}\n"
           "    y_boundary: {min_cm: 0, max_cm: 100}\n"
           "    height_boundary: {min_cm: 0, max_cm: 50}\n"
           "  gps_resolution_cm: 5\n";
}

// map_filename is relative - resolved relative to base_dir by the two-arg
// overload, or path.parent_path() by the one-arg overload. The referenced
// .npy file need not actually exist: loadSimulationConfig only resolves the
// path string, it doesn't open the file.
std::string simulationYaml(const std::string& map_filename = "maps/scenario.npy") {
    return "simulation_config:\n"
           "  map_filename: \"" + map_filename + "\"\n"
           "  map_resolution_cm: 10\n"
           "  initial_drone_position: {x_cm: 50, y_cm: 50, height_cm: 10}\n"
           "  initial_angle_deg: 0\n"
           "  map_axes_offset: {x_offset: 0, y_offset: 0, height_offset: 0}\n";
}

// ---- loadComposition: successful parsing ----

TEST(YamlParser, LoadCompositionParsesNestedFilesRelativeToCompositionDirectory) {
    const auto dir = freshWorkDir("composition_success");
    writeFile(dir / "sim" / "simulation.yaml", simulationYaml());
    writeFile(dir / "mission" / "mission_a.yaml", missionYaml());
    writeFile(dir / "drone" / "drone_a.yaml", droneYaml());
    writeFile(dir / "lidar" / "lidar_a.yaml", lidarYaml());

    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file,
        "simulation_compositions:\n"
        "  simulations:\n"
        "    - simulation_config: \"sim/simulation.yaml\"\n"
        "      mission_configs:\n"
        "        - \"mission/mission_a.yaml\"\n"
        "  drone_configs:\n"
        "    - \"drone/drone_a.yaml\"\n"
        "  lidar_configs:\n"
        "    - \"lidar/lidar_a.yaml\"\n");

    const auto composition = YamlParser::loadComposition(composition_file);

    ASSERT_EQ(composition.simulation_mission_groups.size(), 1u);
    const auto& [sim_config, missions] = composition.simulation_mission_groups.front();
    EXPECT_EQ(sim_config.map_filename, dir / "maps" / "scenario.npy")
        << "map_filename must resolve relative to the composition file's own directory, "
           "not the simulation_config file's directory";
    ASSERT_EQ(missions.size(), 1u);
    EXPECT_EQ(missions.front().max_steps, 500u);

    ASSERT_EQ(composition.drones.size(), 1u);
    ASSERT_EQ(composition.lidars.size(), 1u);
    EXPECT_DOUBLE_EQ(composition.lidars.front().z_max.force_numerical_value_in(cm), 100.0);
}

TEST(YamlParser, LoadCompositionAppliesMapAxesOffsetToMissionBoundaries) {
    const auto dir = freshWorkDir("composition_offset");
    writeFile(dir / "simulation.yaml",
        "simulation_config:\n"
        "  map_filename: \"map.npy\"\n"
        "  map_resolution_cm: 10\n"
        "  initial_drone_position: {x_cm: 0, y_cm: 0, height_cm: 0}\n"
        "  initial_angle_deg: 0\n"
        "  map_axes_offset: {x_offset: 1000, y_offset: 0, height_offset: 0}\n");
    writeFile(dir / "mission.yaml", missionYaml());
    writeFile(dir / "drone.yaml", droneYaml());
    writeFile(dir / "lidar.yaml", lidarYaml());
    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file,
        "simulation_compositions:\n"
        "  simulations:\n"
        "    - simulation_config: \"simulation.yaml\"\n"
        "      mission_configs:\n"
        "        - \"mission.yaml\"\n"
        "  drone_configs:\n"
        "    - \"drone.yaml\"\n"
        "  lidar_configs:\n"
        "    - \"lidar.yaml\"\n");

    const auto composition = YamlParser::loadComposition(composition_file);
    ASSERT_EQ(composition.simulation_mission_groups.size(), 1u);
    const auto& [sim_config, missions] = composition.simulation_mission_groups.front();
    ASSERT_EQ(missions.size(), 1u);
    // mission.yaml's own x_boundary is [0, 100] in the map's local frame;
    // map_axes_offset shifts it by x_offset=1000 into world coordinates.
    EXPECT_DOUBLE_EQ(missions.front().mission_bounds.min_x.force_numerical_value_in(cm), 1000.0);
    EXPECT_DOUBLE_EQ(missions.front().mission_bounds.max_x.force_numerical_value_in(cm), 1100.0);
    EXPECT_DOUBLE_EQ(sim_config.initial_drone_position.x.force_numerical_value_in(cm), 1000.0);
}

// ---- CLI-style path resolution (exercised directly via YamlParser, not by
// spawning the binary - see main()'s own construction of composition_file/
// output_path from argv, which is a thin std::filesystem::path wrapper with
// no logic of its own to test beyond what's covered here) ----

TEST(YamlParser, LoadSimulationConfigSingleArgResolvesMapFilenameRelativeToItsOwnDirectory) {
    const auto dir = freshWorkDir("resolve_single_arg");
    writeFile(dir / "sub" / "simulation.yaml", simulationYaml("maps/foo.npy"));

    const auto config = YamlParser::loadSimulationConfig(dir / "sub" / "simulation.yaml");
    EXPECT_EQ(config.map_filename, dir / "sub" / "maps" / "foo.npy");
}

TEST(YamlParser, LoadSimulationConfigTwoArgResolvesMapFilenameRelativeToGivenBaseDir) {
    const auto dir = freshWorkDir("resolve_two_arg");
    writeFile(dir / "sub" / "simulation.yaml", simulationYaml("maps/foo.npy"));

    // base_dir deliberately different from the file's own parent directory -
    // this is the exact case loadComposition relies on (nested references
    // resolve against the top-level composition file's directory).
    const auto config = YamlParser::loadSimulationConfig(dir / "sub" / "simulation.yaml", dir);
    EXPECT_EQ(config.map_filename, dir / "maps" / "foo.npy");
}

TEST(YamlParser, LoadSimulationConfigResolvesAbsoluteMapFilenameUnchanged) {
    const auto dir = freshWorkDir("resolve_absolute");
    const auto absolute_map = dir / "elsewhere" / "map.npy";
    writeFile(dir / "simulation.yaml", simulationYaml(absolute_map.string()));

    const auto config = YamlParser::loadSimulationConfig(dir / "simulation.yaml");
    EXPECT_EQ(config.map_filename, absolute_map);
}

// ---- Malformed / missing nested files surface as catchable exceptions,
// never a crash (post-1.1 fix: main() now wraps loadComposition in a
// try/catch for exactly this reason) ----

TEST(YamlParser, LoadCompositionThrowsOnMissingNestedDroneConfig) {
    const auto dir = freshWorkDir("missing_nested_drone");
    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file,
        "simulation_compositions:\n"
        "  simulations: []\n"
        "  drone_configs:\n"
        "    - \"does_not_exist.yaml\"\n"
        "  lidar_configs: []\n");

    EXPECT_THROW(YamlParser::loadComposition(composition_file), std::exception);
}

TEST(YamlParser, LoadCompositionThrowsOnMissingNestedSimulationConfig) {
    const auto dir = freshWorkDir("missing_nested_simulation");
    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file,
        "simulation_compositions:\n"
        "  simulations:\n"
        "    - simulation_config: \"missing_simulation.yaml\"\n"
        "      mission_configs: []\n"
        "  drone_configs: []\n"
        "  lidar_configs: []\n");

    EXPECT_THROW(YamlParser::loadComposition(composition_file), std::exception);
}

TEST(YamlParser, LoadCompositionThrowsOnMalformedNestedMissionConfig) {
    const auto dir = freshWorkDir("malformed_nested_mission");
    writeFile(dir / "simulation.yaml", simulationYaml());
    // Missing the required 'mission_config' root key entirely.
    writeFile(dir / "mission.yaml", "not_a_mission_config: {}\n");
    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file,
        "simulation_compositions:\n"
        "  simulations:\n"
        "    - simulation_config: \"simulation.yaml\"\n"
        "      mission_configs:\n"
        "        - \"mission.yaml\"\n"
        "  drone_configs: []\n"
        "  lidar_configs: []\n");

    EXPECT_THROW(YamlParser::loadComposition(composition_file), std::runtime_error);
}

// A yaml-cpp range-for over an empty (or missing) sequence node silently
// iterates zero times rather than throwing - confirmed directly against the
// library - so these four checks are the only thing standing between a
// composition file that lost a whole section and a "successful" run that
// silently does nothing.
TEST(YamlParser, LoadCompositionThrowsWhenThereAreNoSimulations) {
    const auto dir = freshWorkDir("no_simulations");
    writeFile(dir / "drone.yaml", droneYaml());
    writeFile(dir / "lidar.yaml", lidarYaml());
    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file,
        "simulation_compositions:\n"
        "  simulations: []\n"
        "  drone_configs:\n"
        "    - \"drone.yaml\"\n"
        "  lidar_configs:\n"
        "    - \"lidar.yaml\"\n");

    try {
        YamlParser::loadComposition(composition_file);
        FAIL() << "expected loadComposition to throw for zero simulations";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("no simulations"), std::string::npos) << "actual: " << e.what();
    }
}

TEST(YamlParser, LoadCompositionThrowsWhenASimulationHasNoMissions) {
    const auto dir = freshWorkDir("no_missions");
    writeFile(dir / "simulation.yaml", simulationYaml());
    writeFile(dir / "drone.yaml", droneYaml());
    writeFile(dir / "lidar.yaml", lidarYaml());
    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file,
        "simulation_compositions:\n"
        "  simulations:\n"
        "    - simulation_config: \"simulation.yaml\"\n"
        "      mission_configs: []\n"
        "  drone_configs:\n"
        "    - \"drone.yaml\"\n"
        "  lidar_configs:\n"
        "    - \"lidar.yaml\"\n");

    try {
        YamlParser::loadComposition(composition_file);
        FAIL() << "expected loadComposition to throw for a simulation with zero missions";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("no mission_configs"), std::string::npos) << "actual: " << e.what();
    }
}

TEST(YamlParser, LoadCompositionThrowsWhenThereAreNoDroneConfigs) {
    const auto dir = freshWorkDir("no_drones");
    writeFile(dir / "simulation.yaml", simulationYaml());
    writeFile(dir / "mission.yaml", missionYaml());
    writeFile(dir / "lidar.yaml", lidarYaml());
    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file,
        "simulation_compositions:\n"
        "  simulations:\n"
        "    - simulation_config: \"simulation.yaml\"\n"
        "      mission_configs:\n"
        "        - \"mission.yaml\"\n"
        "  drone_configs: []\n"
        "  lidar_configs:\n"
        "    - \"lidar.yaml\"\n");

    try {
        YamlParser::loadComposition(composition_file);
        FAIL() << "expected loadComposition to throw for zero drone_configs";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("no drone_configs"), std::string::npos) << "actual: " << e.what();
    }
}

TEST(YamlParser, LoadCompositionThrowsWhenThereAreNoLidarConfigs) {
    const auto dir = freshWorkDir("no_lidars");
    writeFile(dir / "simulation.yaml", simulationYaml());
    writeFile(dir / "mission.yaml", missionYaml());
    writeFile(dir / "drone.yaml", droneYaml());
    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file,
        "simulation_compositions:\n"
        "  simulations:\n"
        "    - simulation_config: \"simulation.yaml\"\n"
        "      mission_configs:\n"
        "        - \"mission.yaml\"\n"
        "  drone_configs:\n"
        "    - \"drone.yaml\"\n"
        "  lidar_configs: []\n");

    try {
        YamlParser::loadComposition(composition_file);
        FAIL() << "expected loadComposition to throw for zero lidar_configs";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("no lidar_configs"), std::string::npos) << "actual: " << e.what();
    }
}

TEST(YamlParser, LoadCompositionThrowsWhenTopLevelKeyMissing) {
    const auto dir = freshWorkDir("missing_top_level_key");
    const auto composition_file = dir / "composition.yaml";
    writeFile(composition_file, "not_a_composition: {}\n");

    EXPECT_THROW(YamlParser::loadComposition(composition_file), std::runtime_error);
}

} // namespace
} // namespace drone_mapper::io
