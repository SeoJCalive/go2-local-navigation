// The one numerical implementation is signed_distance.py (pure NumPy).
// This shim transfers mj_forward world transforms to embedded CPython.
// No physics flags, contacts, masks or native distance results affect its gate.
#pragma once
#include <Python.h>
#include <mujoco/mujoco.h>
#include <cmath>
#include <stdexcept>
#include <vector>

constexpr double distanceSpacing = .0042;
const double distanceBound = distanceSpacing*std::sqrt(2.)/2.;

inline double robotSignedDistance(const mjModel* model, const mjData* data,
                                  int target, const std::vector<int>& robots,
                                  int* nearest = nullptr, double* sampled = nullptr,
                                  double* bound = nullptr)
{
  static_assert(sizeof(mjtNum) == sizeof(double));
  if (model->geom_type[target] != mjGEOM_BOX && model->geom_type[target] != mjGEOM_CYLINDER)
    throw std::runtime_error("SDF obstacle must be box or cylinder");
  for (int r : robots)
    if (model->geom_type[r] != mjGEOM_SPHERE && model->geom_type[r] != mjGEOM_BOX &&
        model->geom_type[r] != mjGEOM_CYLINDER)
      throw std::runtime_error("SDF robot must be sphere, box or cylinder");
  static const mjModel* cached_model = nullptr;
  static PyObject* instrument = nullptr;
  if (!Py_IsInitialized()) {
    Py_Initialize();
    PyObject* path = PyUnicode_FromString(GO2_SDF_PATH);
    PyList_Insert(PySys_GetObject("path"), 0, path);
    Py_DECREF(path);
  }
  if (cached_model != model) {
    PyObject* module = PyImport_ImportModule("signed_distance");
    if (!module) {PyErr_Print(); throw std::runtime_error("cannot import NumPy SDF instrument");}
    PyObject* klass = PyObject_GetAttrString(module, "Instrument");
    Py_DECREF(module);
    PyObject* types = PyBytes_FromStringAndSize(
      reinterpret_cast<const char*>(model->geom_type), model->ngeom*sizeof(int));
    PyObject* sizes = PyBytes_FromStringAndSize(
      reinterpret_cast<const char*>(model->geom_size), model->ngeom*3*sizeof(double));
    Py_XDECREF(instrument);
    instrument = PyObject_CallFunctionObjArgs(klass, types, sizes, nullptr);
    Py_DECREF(klass); Py_DECREF(types); Py_DECREF(sizes);
    if (!instrument) {PyErr_Print(); throw std::runtime_error("cannot initialize NumPy SDF instrument");}
    cached_model = model;
  }
  PyObject* positions = PyBytes_FromStringAndSize(
    reinterpret_cast<const char*>(data->geom_xpos), model->ngeom*3*sizeof(double));
  PyObject* rotations = PyBytes_FromStringAndSize(
    reinterpret_cast<const char*>(data->geom_xmat), model->ngeom*9*sizeof(double));
  PyObject* ids = PyTuple_New(robots.size());
  for (size_t i = 0; i < robots.size(); ++i)
    PyTuple_SET_ITEM(ids, i, PyLong_FromLong(robots[i]));
  PyObject* result = PyObject_CallMethod(instrument, "distance", "OOiO",
                                        positions, rotations, target, ids);
  Py_DECREF(positions); Py_DECREF(rotations); Py_DECREF(ids);
  if (!result) {PyErr_Print(); throw std::runtime_error("NumPy SDF distance failed");}
  const double distance = PyFloat_AsDouble(PyTuple_GetItem(result, 0));
  if (nearest) *nearest = PyLong_AsLong(PyTuple_GetItem(result, 1));
  if (sampled) *sampled = PyFloat_AsDouble(PyTuple_GetItem(result, 2));
  if (bound) *bound = PyFloat_AsDouble(PyTuple_GetItem(result, 3));
  Py_DECREF(result);
  return distance;
}

inline double signedGeomDistance(const mjModel* model, const mjData* data, int a, int b)
{
  return robotSignedDistance(model, data, a, {b});
}
