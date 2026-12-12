/** Validate integrated desktop arm motion against the same self-collision geometry as the planner. */
#include "standalone.hpp"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <algorithm>
#include <cmath>

namespace {
using Angles = std::array<double, 9>;

class SimulationContacts {
public:
    SimulationContacts(const std::string &model, const std::array<std::string, 9> &names)
        : scene_(model), names_(names), snapshot_(scene_.initial()),
          step_(YAML::LoadFile((std::filesystem::path(model) / "policy.yaml").string())
                    ["trajectory_check_step_rad"].as<double>())
    {
        if (!std::isfinite(step_) || step_ <= 0.) throw std::invalid_argument("Invalid collision sample interval");
        for (const auto &name : names_) snapshot_.at(name);
    }

    /** Return the last clear fraction of a substep, including both fingers. */
    double clear_fraction(const Angles &start, const Angles &goal)
    {
        double travel = 0.;
        for (std::size_t i = 0; i < start.size(); ++i) {
            if (!std::isfinite(start[i]) || !std::isfinite(goal[i])) throw std::invalid_argument("Invalid simulated joint");
            travel = std::max(travel, std::abs(goal[i] - start[i]));
        }
        const auto samples = std::max(1, static_cast<int>(std::ceil(travel / step_)));
        for (int sample = 1; sample <= samples; ++sample) {
            const double u = double(sample) / samples;
            for (std::size_t i = 0; i < start.size(); ++i)
                snapshot_.at(names_[i]) = sample == samples ? goal[i] : start[i] + u * (goal[i] - start[i]);
            if (!scene_.valid(snapshot_)) return double(sample - 1) / samples;
        }
        return 1.;
    }

private:
    right_arm::Scene scene_;
    std::array<std::string, 9> names_;
    right_arm::Snapshot snapshot_;
    double step_;
};
}

PYBIND11_MODULE(right_arm_sim_contacts, m)
{
    pybind11::class_<SimulationContacts>(m, "SimulationContacts")
        .def(pybind11::init<const std::string &, const std::array<std::string, 9> &>())
        .def("clear_fraction", &SimulationContacts::clear_fraction);
}
