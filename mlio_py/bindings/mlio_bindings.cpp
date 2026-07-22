#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/functional.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>

#include "mlio_core/DataTypes.h"
#include "mlio_core/MLIOEstimator.h"

namespace py = pybind11;
using namespace mlio;

// ---------------------------------------------------------------------------
// Helper: convert a Python numpy Nx3 array to std::vector<Eigen::Vector3d>
// ---------------------------------------------------------------------------
static std::vector<Eigen::Vector3d> numpyToPoints(
        const py::array_t<double, py::array::c_style | py::array::forcecast>& arr) {
    if (arr.ndim() != 2 || arr.shape(1) < 3)
        throw std::runtime_error("mlio_core: point cloud must be Nx3 (or wider) float64 array");
    const double* ptr = arr.data();
    std::size_t n = static_cast<std::size_t>(arr.shape(0));
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(n);
    for (std::size_t i = 0; i < n; ++i)
        pts.emplace_back(ptr[i * arr.shape(1)],
                         ptr[i * arr.shape(1) + 1],
                         ptr[i * arr.shape(1) + 2]);
    return pts;
}

// ---------------------------------------------------------------------------
// Helper: convert std::vector<Eigen::Vector3d> → numpy Nx3
// ---------------------------------------------------------------------------
static py::array_t<double> pointsToNumpy(const std::vector<Eigen::Vector3d>& pts) {
    py::array_t<double> out({static_cast<py::ssize_t>(pts.size()), static_cast<py::ssize_t>(3)});
    auto buf = out.mutable_unchecked<2>();
    for (std::size_t i = 0; i < pts.size(); ++i) {
        buf(i, 0) = pts[i].x();
        buf(i, 1) = pts[i].y();
        buf(i, 2) = pts[i].z();
    }
    return out;
}

// ---------------------------------------------------------------------------
// GIL safety for output callbacks
//
// onState/onScan/onLocalMap are invoked from mlio_core's own background
// optimizer thread (a plain std::thread, never touched by the Python
// interpreter), NOT from the thread that called feed_imu()/feed_lidar().
// A raw std::function wrapping a Python callable must NOT be invoked
// without holding the GIL — doing so corrupts CPython's interpreter state
// and segfaults, often only under real thread contention (e.g. once a Qt/
// GL event loop is also running), which makes it easy to miss in simple
// single-threaded testing. Wrap every Python callback assigned here with
// py::gil_scoped_acquire so it is always safe to call from any thread.
// ---------------------------------------------------------------------------
template <typename... Args>
static std::function<void(Args...)> withGil(std::function<void(Args...)> cb) {
    return [cb = std::move(cb)](Args... args) {
        py::gil_scoped_acquire acquire;
        cb(args...);
    };
}

// ---------------------------------------------------------------------------
// Module
// ---------------------------------------------------------------------------

PYBIND11_MODULE(mlio_core, m) {
    m.doc() = "MLIO — ROS-free multi-LiDAR IMU odometry Python bindings";

    // -----------------------------------------------------------------------
    // ImuMeasurement
    // -----------------------------------------------------------------------
    py::class_<ImuMeasurement>(m, "ImuMeasurement")
        .def(py::init<>())
        .def_readwrite("timestamp", &ImuMeasurement::timestamp)
        .def_readwrite("acc",  &ImuMeasurement::acc)
        .def_readwrite("gyro", &ImuMeasurement::gyro)
        .def("__repr__", [](const ImuMeasurement& i) {
            return "<ImuMeasurement t=" + std::to_string(i.timestamp) + ">";
        });

    // -----------------------------------------------------------------------
    // LidarFrame
    // -----------------------------------------------------------------------
    py::class_<LidarFrame>(m, "LidarFrame")
        .def(py::init<>())
        .def_readwrite("timestamp", &LidarFrame::timestamp)
        .def_readwrite("frame_id",  &LidarFrame::frame_id)
        // Expose points as Nx3 numpy array
        .def_property("points",
            [](const LidarFrame& lf) { return pointsToNumpy(lf.points); },
            [](LidarFrame& lf, const py::array_t<double>& arr) {
                lf.points = numpyToPoints(arr);
            })
        .def("__repr__", [](const LidarFrame& lf) {
            return "<LidarFrame frame_id='" + lf.frame_id + "' t="
                   + std::to_string(lf.timestamp)
                   + " pts=" + std::to_string(lf.points.size()) + ">";
        });

    // -----------------------------------------------------------------------
    // GnssMeasurement
    // -----------------------------------------------------------------------
    py::class_<GnssMeasurement>(m, "GnssMeasurement")
        .def(py::init<>())
        .def_readwrite("timestamp", &GnssMeasurement::timestamp)
        .def_readwrite("latitude",  &GnssMeasurement::latitude)
        .def_readwrite("longitude", &GnssMeasurement::longitude)
        .def_readwrite("altitude",  &GnssMeasurement::altitude)
        .def_readwrite("cov_xyz",   &GnssMeasurement::cov_xyz)
        .def("__repr__", [](const GnssMeasurement& g) {
            return "<GnssMeasurement t=" + std::to_string(g.timestamp) + ">";
        });

    // -----------------------------------------------------------------------
    // WheelSpeed
    // -----------------------------------------------------------------------
    py::class_<WheelSpeed>(m, "WheelSpeed")
        .def(py::init<>())
        .def_readwrite("timestamp", &WheelSpeed::timestamp)
        .def_readwrite("speed",     &WheelSpeed::speed);

    // -----------------------------------------------------------------------
    // StateOutput
    // -----------------------------------------------------------------------
    py::class_<StateOutput>(m, "StateOutput")
        .def(py::init<>())
        .def_readwrite("timestamp",      &StateOutput::timestamp)
        .def_readwrite("T_odom_imu",     &StateOutput::T_odom_imu)
        .def_readwrite("T_odom_imu_opt", &StateOutput::T_odom_imu_opt)
        .def_readwrite("T_map_imu",      &StateOutput::T_map_imu)
        .def_readwrite("has_optimized",  &StateOutput::has_optimized)
        .def_readwrite("velocity",       &StateOutput::velocity)
        .def_readwrite("angular_vel",    &StateOutput::angular_vel)
        .def_readwrite("acc_bias",       &StateOutput::acc_bias)
        .def_readwrite("gyro_bias",      &StateOutput::gyro_bias)
        .def_readwrite("cov_pose",       &StateOutput::cov_pose)
        .def_readwrite("cov_vel",        &StateOutput::cov_vel)
        .def("__repr__", [](const StateOutput& s) {
            return "<StateOutput t=" + std::to_string(s.timestamp) + ">";
        });

    // -----------------------------------------------------------------------
    // ScanOutput
    // -----------------------------------------------------------------------
    py::class_<ScanOutput>(m, "ScanOutput")
        .def(py::init<>())
        .def_readwrite("timestamp",     &ScanOutput::timestamp)
        .def_readwrite("frame_id",      &ScanOutput::frame_id)
        .def_property("points_odom",
            [](const ScanOutput& s) { return pointsToNumpy(s.points_odom); },
            [](ScanOutput& s, const py::array_t<double>& arr) {
                s.points_odom = numpyToPoints(arr);
            })
        .def_readwrite("T_odom_lidar",  &ScanOutput::T_odom_lidar)
        .def_readwrite("T_odom_imu",    &ScanOutput::T_odom_imu)
        .def("__repr__", [](const ScanOutput& s) {
            return "<ScanOutput frame='" + s.frame_id + "' t="
                   + std::to_string(s.timestamp)
                   + " pts=" + std::to_string(s.points_odom.size()) + ">";
        });

    // -----------------------------------------------------------------------
    // MLIOEstimator
    // -----------------------------------------------------------------------
    py::class_<MLIOEstimator>(m, "MLIOEstimator")
        .def(py::init<const std::string&, const std::string&>(),
             py::arg("params_yaml"), py::arg("calib_yaml"),
             "Create the estimator from two YAML config files.\n\n"
             "  params_yaml : path to mlio_params.yaml\n"
             "  calib_yaml  : path to calibration.yaml")

        // ---- Input feed methods ----
        .def("feed_imu",
             [](MLIOEstimator& self, double t,
                const Eigen::Ref<const Eigen::Vector3d>& acc,
                const Eigen::Ref<const Eigen::Vector3d>& gyro) {
                 self.feedImu(t, acc, gyro);
             },
             py::arg("timestamp"), py::arg("acc"), py::arg("gyro"),
             "Feed one IMU measurement (acc and gyro as length-3 numpy arrays).")

        .def("feed_lidar",
             [](MLIOEstimator& self, const std::string& frame_id,
                double t,
                const py::array_t<double>& pts) {
                 LidarFrame lf;
                 lf.timestamp = t;
                 lf.frame_id  = frame_id;
                 lf.points    = numpyToPoints(pts);
                 self.feedLidar(lf);
             },
             py::arg("frame_id"), py::arg("timestamp"), py::arg("points"),
             "Feed one LiDAR scan.\n\n"
             "  frame_id : string matching a frame in calibration.yaml\n"
             "  timestamp: float seconds\n"
             "  points   : Nx3 (or Nx4) float64 numpy array in sensor frame")

        .def("feed_gnss",
             [](MLIOEstimator& self, double t,
                double lat, double lon, double alt,
                const Eigen::Ref<const Eigen::Vector3d>& cov_xyz) {
                 GnssMeasurement g;
                 g.timestamp = t;
                 g.latitude  = lat;
                 g.longitude = lon;
                 g.altitude  = alt;
                 g.cov_xyz   = cov_xyz;
                 self.feedGnss(g);
             },
             py::arg("timestamp"),
             py::arg("lat"), py::arg("lon"), py::arg("alt"),
             py::arg("cov_xyz"),
             "Feed one GNSS fix (lat/lon/alt in degrees/metres, cov_xyz in m^2).")

        .def("feed_wheel_speed",
             [](MLIOEstimator& self, double t, double speed) {
                 self.feedWheelSpeed({t, speed});
             },
             py::arg("timestamp"), py::arg("speed"),
             "Feed a wheel-speed measurement [m/s] for zero-motion detection.")

        // ---- Output callbacks ----
        .def_property("on_state",
            [](const MLIOEstimator& self) { return self.onState; },
            [](MLIOEstimator& self, std::function<void(const StateOutput&)> cb) {
                self.onState = withGil(std::move(cb));
            },
            "Callable[StateOutput] — fired every IMU step after graph init.")

        .def_property("on_local_map",
            [](const MLIOEstimator& self) { return self.onLocalMap; },
            [](MLIOEstimator& self,
               std::function<void(const std::vector<Eigen::Vector3d>&)> cb) {
                self.onLocalMap = withGil(std::move(cb));
            },
            "Callable[list[Vector3d]] — fired when the local voxel map updates.")

        .def_property("on_scan",
            [](const MLIOEstimator& self) { return self.onScan; },
            [](MLIOEstimator& self, std::function<void(const ScanOutput&)> cb) {
                self.onScan = withGil(std::move(cb));
            },
            "Callable[ScanOutput] — fired after each LiDAR registration.")

        // ---- Convenience overload: on_local_map delivers numpy directly ----
        .def("set_map_callback",
             [](MLIOEstimator& self, std::function<void(py::array_t<double>)> cb) {
                 self.onLocalMap = withGil(std::function<void(const std::vector<Eigen::Vector3d>&)>(
                     [cb](const std::vector<Eigen::Vector3d>& pts) {
                         cb(pointsToNumpy(pts));
                     }));
             },
             py::arg("callback"),
             "Set a callback that receives the local map as an Nx3 numpy array.")

        .def("set_scan_callback",
             [](MLIOEstimator& self, std::function<void(const ScanOutput&)> cb) {
                 self.onScan = withGil(std::move(cb));
             },
             py::arg("callback"),
             "Set a callback that receives ScanOutput after each registration.");

    // -----------------------------------------------------------------------
    // Free helper: numpy Nx3 → list of Vector3d (exposed for testing)
    // -----------------------------------------------------------------------
    m.def("numpy_to_points",
          [](const py::array_t<double>& arr) { return numpyToPoints(arr); },
          "Convert an Nx3 float64 numpy array to a list of Eigen::Vector3d.");

    m.def("points_to_numpy", &pointsToNumpy,
          "Convert a list of Eigen::Vector3d to an Nx3 float64 numpy array.");
}
