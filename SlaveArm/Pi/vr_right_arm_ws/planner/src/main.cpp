#include "standalone.hpp"
#include <ompl/util/Console.h>
#include <ompl/util/RandomNumbers.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

/** Check joint-space polylines against a frozen scene. Each route starts at the supplied snapshot. */
static int check_routes(const std::filesystem::path &model)
{
    using namespace right_arm;
    Scene scene(model);
    const auto request = YAML::Load(std::cin);
    scene.set_obstacles(request["obstacles"]);
    auto positions = scene.snapshot(request["joints"]);
    const arm_v2_cat::geometric::Chain chain(scene.robot(), "right_tool0", "right_base_link");
    Joints anchor;
    for (int i = 0; i < 7; ++i) anchor[i] = positions.at(chain.names()[i]);
    std::string reason;
    if (!scene.valid(positions, &reason)) throw std::invalid_argument("Invalid start: " + reason);
    const auto routes = request["routes"];
    if (!routes.IsSequence() || routes.size() == 0 || routes.size() > 40)
        throw std::invalid_argument("Expected 1 to 40 routes");
    const auto policy = YAML::LoadFile((model / "policy.yaml").string());
    const double step = policy["trajectory_check_step_rad"].as<double>();
    if (!std::isfinite(step) || step <= 0.) throw std::invalid_argument("Invalid collision check step");
    YAML::Emitter response;
    response.SetStringFormat(YAML::DoubleQuoted);
    response << YAML::Flow << YAML::BeginSeq;
    for (const auto &route : routes) {
        if (!route.IsSequence() || route.size() == 0 || route.size() > 24)
            throw std::invalid_argument("Expected 1 to 24 waypoints");
        Joints from = anchor;
        reason.clear();
        std::size_t segment = 0;
        for (const auto &waypoint : route) {
            const auto angles = waypoint.as<std::vector<double>>();
            if (angles.size() != 7) throw std::invalid_argument("Expected seven joint angles");
            const Joints to = Eigen::Map<const Joints>(angles.data());
            if (!to.allFinite()) throw std::invalid_argument("Nonfinite waypoint");
            const auto delta = (to - from).eval();
            const double samples = std::ceil(delta.cwiseAbs().maxCoeff() / step);
            if (samples > 100000.) throw std::invalid_argument("Segment exceeds check budget");
            const int count = std::max(1, static_cast<int>(samples));
            for (int j = 1; j <= count; ++j) {
                const Joints q = j == count ? to : (from + (double(j) / count) * delta).eval();
                for (int i = 0; i < 7; ++i) positions.at(chain.names()[i]) = q[i];
                if (!scene.valid(positions, &reason)) break;
            }
            if (!reason.empty()) break;
            from = to;
            ++segment;
        }
        response << YAML::Flow << YAML::BeginMap << YAML::Key << "valid" << YAML::Value << reason.empty();
        if (!reason.empty()) response << YAML::Key << "segment" << YAML::Value << segment
                                     << YAML::Key << "reason" << YAML::Value << reason;
        response << YAML::EndMap;
    }
    response << YAML::EndSeq;
    std::cout << response.c_str() << '\n';
    return 0;
}

int main(int argc, char **argv)
{
    using namespace right_arm;
    try
    {
        if (argc == 3 && std::string(argv[2]) == "--check-routes")
            return check_routes(argv[1]);
        if (argc != 4)
        {
            std::cerr << "Usage: right_arm_plan MODEL_DIR REQUEST.yaml OUTPUT.csv\n";
            return 2;
        }
        const std::filesystem::path model(argv[1]);
        const auto request = YAML::LoadFile(argv[2]);
        const auto policy = YAML::LoadFile((model / "policy.yaml").string());
        if (request["seed"]) { ompl::RNG::setSeed(request["seed"].as<unsigned>()); }
        ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);
        Scene scene(model);
        const auto started = Clock::now();
        const auto result = plan(scene, policy, request);
        const double total_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
        std::ofstream out(argv[3]);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << std::setprecision(17) << "time_s";
        const auto side = request["arm"].as<std::string>();
        const arm_v2_cat::geometric::Chain chain(scene.robot(), side + "_tool0", side + "_base_link");
        for (const auto *prefix : {"position_rad:", "velocity_rad_s:", "acceleration_rad_s2:"})
        {
            for (const auto &name : chain.names()) { out << ',' << prefix << name; }
        }
        out << '\n';
        for (const auto &sample : result.samples)
        {
            out << sample.time;
            for (const auto *values : {&sample.position, &sample.velocity, &sample.acceleration})
            {
                for (int i = 0; i < 7; ++i) { out << ',' << (*values)[i]; }
            }
            out << '\n';
        }
        out.close();
        std::cout << std::fixed << std::setprecision(3)
                  << "planning_ms=" << total_ms << " ik_ms=" << result.ik_ms
                  << " search_ms=" << result.search_ms << " timing_fcl_ms=" << result.timing_ms
                  << " goals=" << result.goals << " waypoints=" << result.waypoints
                  << " checks=" << result.collision_checks << " samples=" << result.samples.size()
                  << " duration_s=" << result.samples.back().time << '\n';
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
