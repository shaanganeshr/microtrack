#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "microtrack/tracker.hpp"

namespace py=pybind11;

PYBIND11_MODULE(microtrack_py, m){
    py::class_<microtrack::Detection>(m, "Detection")
        .def(py::init<float, float>(), py::arg("x"), py::arg("y"))
        .def_readwrite("x", &microtrack::Detection::x)
        .def_readwrite("y", &microtrack::Detection::y);

    py::class_<microtrack::Track>(m, "Track")
        .def_property_readonly("id", &microtrack::Track::id)
        .def_property_readonly("x", &microtrack::Track::x)
        .def_property_readonly("y", &microtrack::Track::y);

    py::class_<microtrack::Tracker>(m, "Tracker")
        .def(py::init<float, int, int>(),
            py::arg("max_distance")=10.0f,
            py::arg("min_hits")=3,
            py::arg("max_age")=2)
        .def("update", &microtrack::Tracker::update,
            py::arg("detections"), 
            py::arg("dt")=1.0f);

}