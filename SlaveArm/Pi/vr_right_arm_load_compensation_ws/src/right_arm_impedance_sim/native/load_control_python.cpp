#include "load_control.hpp"

#include <pybind11/eigen.h>
#include <pybind11/functional.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace right_arm::load;

PYBIND11_MODULE(pi_load_control, module)
{
    py::class_<Tuning>(module, "Tuning")
        .def(py::init<>())
        .def_readwrite("peak", &Tuning::peak)
        .def_readwrite("continuous", &Tuning::continuous)
        .def_readwrite("low", &Tuning::low)
        .def_readwrite("high", &Tuning::high)
        .def_readwrite("integral_gain", &Tuning::integral_gain)
        .def_readwrite("return_damping", &Tuning::return_damping)
        .def_readwrite("search_period", &Tuning::search_period)
        .def_readwrite("smoothing", &Tuning::smoothing)
        .def_readwrite("posture_speed", &Tuning::posture_speed)
        .def_readwrite("demand_scale", &Tuning::demand_scale)
        .def_readwrite("search_step", &Tuning::search_step)
        .def_readwrite("distance_cost", &Tuning::distance_cost);
    py::class_<LoadControl>(module, "LoadControl")
        .def(py::init<const Tuning&>())
        .def("reset", &LoadControl::reset)
        .def_property_readonly("bias", &LoadControl::bias)
        .def_property_readonly("wrench", &LoadControl::wrench)
        .def_property_readonly("qp_solves", &LoadControl::qp_solves)
        .def("step", [](LoadControl& self, double stamp, const Joint& position, const Joint& velocity,
                        const Joint& accepted, const Joint& sent, std::optional<std::uint32_t> receipt,
                        const Joint& support, const Joint& base, const Joint& reference,
                        const Joint& speed, const Wrench& stiffness, const Wrench& damping) {
            return self.step(Feedback{stamp, position, velocity, accepted, sent, support, base, receipt},
                             reference, speed, stiffness, damping);
        });
    py::class_<RedundantPosture>(module, "RedundantPosture")
        .def(py::init<const Tuning&>())
        .def("reset", &RedundantPosture::reset)
        .def("step", [](RedundantPosture& self, double t, double dt, const Joint& reference,
                        const Wrench& correction, double payload, const Eigen::Vector3d& com,
                        const Eigen::Vector2d& fingers, const CollisionCheck& clear) {
            const auto result = self.step(t, dt, reference, correction, payload, com, fingers, clear);
            return py::make_tuple(result.reference, result.velocity, result.nominal_capacity, result.capacity);
        }, py::arg("stamp"), py::arg("dt"), py::arg("reference"), py::arg("correction"),
           py::arg("payload"), py::arg("com"), py::arg("fingers"), py::arg("clear") = nullptr);
}
