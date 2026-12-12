#include "wired_kernel.hpp"
#include "wired_loop.hpp"
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
namespace py = pybind11;
PYBIND11_MODULE(pi_wired_impedance, m) {
    py::class_<CartesianQP>(m, "Controller")
        .def(py::init<Chain, M, V, V, V, V, V, V, double>())
        .def("step", &CartesianQP::step, py::call_guard<py::gil_scoped_release>())
        .def("set_tuning", &CartesianQP::set_tuning)
        .def("set_tracking", &CartesianQP::set_tracking)
        .def("set_joint_velocity_damping", &CartesianQP::set_joint_velocity_damping)
        .def_property_readonly("stiffness_scale", &CartesianQP::stiffness_scale)
        .def_property_readonly("damping_scale", &CartesianQP::damping_scale)
        .def_readwrite("horizon", &CartesianQP::horizon)
        .def_readonly("kkt", &CartesianQP::kkt)
        .def_readonly("requested", &CartesianQP::requested)
        .def_readonly("headroom", &CartesianQP::headroom)
        .def_readonly("limited", &CartesianQP::limited)
        .def_readonly("slew_limited", &CartesianQP::slew_limited)
        .def_readonly("braking_limited", &CartesianQP::braking_limited)
        .def_readonly("peak_limited", &CartesianQP::peak_limited)
        .def_readonly("mpc_steps", &CartesianQP::mpc_steps);

    py::class_<WiredLoop>(m, "WiredLoop")
        .def(py::init<const CartesianQP &, int, uint32_t, uint32_t>())
        .def("reference", &WiredLoop::reference)
        .def("clear", &WiredLoop::clear)
        .def("last",
             [](WiredLoop &self) {
                 auto data = self.last();
                 return py::make_tuple(py::bytes(reinterpret_cast<const char *>(data.state.body.data()),
                                                 data.state.body.size()),
                                       data.state.received_us, data.source, data.id, data.at, data.holding,
                                       data.sent, data.ideal, data.budget, data.flags, data.compute_us,
                                       data.error, data.reference_at, data.prediction_s * 1000.,
                                       data.slew_limited, data.braking_limited);
             })
        .def("close", &WiredLoop::close, py::call_guard<py::gil_scoped_release>());
}
