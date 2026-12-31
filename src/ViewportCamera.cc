/// ViewportCamera exposes the gz GUI user-camera over ROS 2 so external scripts
/// can frame and record scenes without touching gz directly. Each render frame the
/// camera pose is composed as reference * local: the reference is the world origin,
/// a constant pose, or a tracked entity (sampled from the ECM in Update), and the
/// local pose comes from the one-shot set_view service or the streamed cmd_view
/// topic. set_view snaps, cmd_view is a buffer of timestamped keyframes interpolated
/// by time, so publish jitter is invisible as long as a keyframe leads the clock.
/// ROS lives on its own spin thread, state crosses to the render thread under a mutex.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/Helpers.hh>
#include <gz/gui/MainWindow.hh>

#include <gz/msgs/serialized_map.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>

#include <gz/math/Angle.hh>
#include <gz/math/Matrix4.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

#include <gz/plugin/Register.hh>

#include <gz/rendering/Camera.hh>
#include <gz/rendering/Image.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Visual.hh>

#include <sdf/Box.hh>
#include <sdf/Geometry.hh>
#include <sdf/Mesh.hh>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <viewport_control_msgs/msg/viewport_view.hpp>
#include <viewport_control_msgs/srv/viewport_capture.hpp>
#include <viewport_control_msgs/srv/viewport_set_cutaway.hpp>
#include <viewport_control_msgs/srv/viewport_set_projection.hpp>
#include <viewport_control_msgs/srv/viewport_set_reference_frame.hpp>
#include <viewport_control_msgs/srv/viewport_set_view.hpp>
#include <viewport_cutaway/cutaway.hpp>

#include "arena_gz_plugins/ViewportCamera.hh"

namespace arena_gz_plugins
{

using namespace std::chrono_literals;

using SetView = viewport_control_msgs::srv::ViewportSetView;
using SetReferenceFrame = viewport_control_msgs::srv::ViewportSetReferenceFrame;
using SetCutaway = viewport_control_msgs::srv::ViewportSetCutaway;
using SetProjection = viewport_control_msgs::srv::ViewportSetProjection;
using Capture = viewport_control_msgs::srv::ViewportCapture;
using ViewportView = viewport_control_msgs::msg::ViewportView;

namespace
{
// Arena pins the gz world origin to map (static map->odom at the origin), so the
// user-camera world pose is map-frame.
constexpr const char * kPoseFrame = "map";

// A gated capture asks the server for a full state once its sim time is reached and
// grabs this many renders after the reply reached the GUI. The scene broadcaster
// throttles pose updates on wall time, so a stepped sim's single iteration rarely
// gets published and the scene would show poses several frames old.
constexpr unsigned int kCaptureSettleRenders = 2;

// Slack of the capture gate, the world clock stops this close to a pose packet.
constexpr auto kCaptureTolerance = 5us;

// GuiRunner's queued OnStateQt slot is declared with this spelling of the type.
namespace msgs = gz::msgs;
// Publish the camera pose every Nth render frame, ~10 Hz at 60 fps.
constexpr unsigned int kPublishEveryNFrames = 6;
// Release the camera to manual control this long after the last cmd_view. Larger
// than the helper's keyframe lead so the interpolation buffer plays out first.
constexpr auto kStreamTimeout = 400ms;
// A camera move beyond these thresholds while only tracking (no live stream) is
// read as the user grabbing the view, which releases the track.
constexpr double kManualPosEps = 0.01;  // m
constexpr double kManualAngEps = 0.01;  // rad

constexpr auto kWallScanPeriod = 500ms;
// Visual of the door leaves and cabin panels, which hide like walls.
constexpr const char * kInWallVisual = "in_wall";

viewport_cutaway::Vec3 ToArray(const gz::math::Vector3d & _v)
{
  return {_v.X(), _v.Y(), _v.Z()};
}

// Size of a box, or of a unit cube mesh of Arena's textured boxes, which its scale stretches to it.
std::optional<gz::math::Vector3d> BoxSize(const sdf::Geometry & _geometry)
{
  if (const sdf::Box * box = _geometry.BoxShape())
    return box->Size();
  const sdf::Mesh * mesh = _geometry.MeshShape();
  if (mesh && mesh->Uri().find("/tiled_box_") != std::string::npos)
    return mesh->Scale();
  return std::nullopt;
}

// The wall a model belongs to, `<env>/wall_<n>` of `<env>/wall_<n>` and `<env>/wall_<n>_obj_<i>`.
std::optional<std::string> WallOf(const std::string & _name)
{
  if (_name.find("wall_") == std::string::npos)
    return std::nullopt;
  static const std::regex kWall("^((?:.*/)?wall_[0-9]+)(?:_obj_[0-9]+)?$");
  std::smatch match;
  if (!std::regex_match(_name, match, kWall))
    return std::nullopt;
  return match[1].str();
}

// Every wall of the scene: its models, and its boxes under the index of the wall.
struct Walls
{
  std::vector<std::vector<gz::sim::Entity>> models;
  std::vector<viewport_cutaway::Box> boxes;
};

bool SameBoxes(
  const std::vector<viewport_cutaway::Box> & _a, const std::vector<viewport_cutaway::Box> & _b)
{
  return std::equal(_a.begin(), _a.end(), _b.begin(), _b.end(), [](const auto & _x, const auto & _y)
    {
      return _x.center == _y.center && _x.axes == _y.axes && _x.half == _y.half && _x.wall == _y.wall;
    });
}

// What the hidden walls were picked for.
struct CutawayState
{
  gz::math::Pose3d pose;
  gz::math::Matrix4d projection;
  std::shared_ptr<const Walls> walls;
  int depth{0};

  bool operator==(const CutawayState & _other) const
  {
    return this->pose == _other.pose && this->projection == _other.projection &&
      this->walls == _other.walls && this->depth == _other.depth;
  }
};

// Zero-roll look-at: orient a gz camera (forward +X, up +Z) from eye to target.
gz::math::Quaterniond LookAt(
  const gz::math::Vector3d & _eye, const gz::math::Vector3d & _target)
{
  gz::math::Vector3d dir = _target - _eye;
  if (dir.Length() < 1e-9)
    return gz::math::Quaterniond::Identity;
  dir.Normalize();
  const double yaw = std::atan2(dir.Y(), dir.X());
  const double pitch = -std::asin(std::clamp(dir.Z(), -1.0, 1.0));
  return gz::math::Quaterniond(0.0, pitch, yaw);
}

// Drop the reference-frame rotation channels the caller chose not to inherit.
gz::math::Pose3d ReduceReference(const gz::math::Pose3d & _pose, uint8_t _mode)
{
  switch (_mode)
  {
    case SetReferenceFrame::Request::YAW_ONLY:
      return gz::math::Pose3d(
        _pose.Pos(), gz::math::Quaterniond(0.0, 0.0, _pose.Rot().Yaw()));
    case SetReferenceFrame::Request::POSITION_ONLY:
      return gz::math::Pose3d(_pose.Pos(), gz::math::Quaterniond::Identity);
    default:  // FULL
      return _pose;
  }
}

gz::math::Pose3d ToPose(const geometry_msgs::msg::Pose & _p)
{
  return gz::math::Pose3d(
    gz::math::Vector3d(_p.position.x, _p.position.y, _p.position.z),
    gz::math::Quaterniond(
      _p.orientation.w, _p.orientation.x, _p.orientation.y, _p.orientation.z));
}

std::chrono::steady_clock::duration ToDuration(const builtin_interfaces::msg::Time & _t)
{
  return std::chrono::seconds(_t.sec) + std::chrono::nanoseconds(_t.nanosec);
}

// True if pose _a differs meaningfully from _b, used to spot a manual camera grab.
bool Moved(const gz::math::Pose3d & _a, const gz::math::Pose3d & _b)
{
  if ((_a.Pos() - _b.Pos()).Length() > kManualPosEps)
    return true;
  const gz::math::Quaterniond dq = _a.Rot() * _b.Rot().Inverse();
  return 2.0 * std::acos(std::min(1.0, std::abs(dq.W()))) > kManualAngEps;
}

// The reference world pose: a tracked entity (once sampled), else the constant
// refPose, else the world origin for a tracked-but-unresolved entity.
gz::math::Pose3d ResolveReference(const std::string & _refEntity,
  const gz::math::Pose3d & _refPose, uint8_t _refMode,
  const std::optional<gz::math::Pose3d> & _refTargetPose)
{
  if (_refEntity.empty())
    return ReduceReference(_refPose, _refMode);
  if (_refTargetPose)
    return ReduceReference(*_refTargetPose, _refMode);
  return gz::math::Pose3d::Zero;
}

// Compose the camera world pose: reference * local, keeping the aim world-stable
// when requested. The single source the live drive and capture both go through.
gz::math::Pose3d ComposeWorld(const gz::math::Pose3d & _ref,
  const gz::math::Pose3d & _local, bool _worldOrientation)
{
  return gz::math::Pose3d(
    _ref.Pos() + _ref.Rot() * _local.Pos(),
    _worldOrientation ? _local.Rot() : _ref.Rot() * _local.Rot());
}

// One streamed keyframe: a local-frame pose tagged with the wall time it is due.
struct Keyframe
{
  rclcpp::Time time;
  gz::math::Pose3d local;
  bool worldOrientation;
  double fov;  // <= 0 leaves fov unchanged
  double clipNear;  // 0 leaves it unchanged, < 0 restores the default
};

// Sim-agnostic interpolation core: sample the buffered keyframes at _now, lerping
// position and slerping orientation between the two bracketing the time, clamping
// to the ends outside the buffered span. Leaves the outputs untouched if empty.
// A jitter buffer like this is why publish rate stops mattering: as long as a
// keyframe leads _now, a late or missing publish is invisible.
void SampleBuffer(const std::deque<Keyframe> & _buf, const rclcpp::Time & _now,
  gz::math::Pose3d & _local, bool & _worldOrientation, double & _fov, double & _clipNear)
{
  if (_buf.empty())
    return;
  if (_now <= _buf.front().time)
  {
    _local = _buf.front().local;
    _worldOrientation = _buf.front().worldOrientation;
    _fov = _buf.front().fov;
    _clipNear = _buf.front().clipNear;
    return;
  }
  if (_now >= _buf.back().time)
  {
    _local = _buf.back().local;
    _worldOrientation = _buf.back().worldOrientation;
    _fov = _buf.back().fov;
    _clipNear = _buf.back().clipNear;
    return;
  }
  std::size_t i = 1;
  while (i < _buf.size() && _buf[i].time < _now)
    ++i;
  const Keyframe & a = _buf[i - 1];
  const Keyframe & b = _buf[i];
  const double span = (b.time - a.time).seconds();
  const double alpha = span > 1e-9 ? (_now - a.time).seconds() / span : 1.0;
  _local = gz::math::Pose3d(
    a.local.Pos() + (b.local.Pos() - a.local.Pos()) * alpha,
    gz::math::Quaterniond::Slerp(alpha, a.local.Rot(), b.local.Rot(), true));
  _worldOrientation = b.worldOrientation;
  _fov = b.fov > 0.0 ? b.fov : a.fov;
  _clipNear = b.clipNear != 0.0 ? b.clipNear : a.clipNear;
}
}  // namespace

class ViewportCameraPrivate
{
public:
  void SpinLoop()
  {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(this->ros);
    // spin_once blocks up to the timeout for work, so it stays responsive without
    // busy-waiting and re-checks the stop flag each wake for a clean teardown.
    while (rclcpp::ok() && !this->stopSpin)
      exec.spin_once(100ms);
  }

  // GUI thread. Locate gz-sim's GuiRunner and open the service full states come back on.
  void FindGuiRunner()
  {
    if (this->guiRunner)
      return;
    QObject * runner = nullptr;
    for (QObject * child : gz::gui::App()->children())
    {
      if (std::string(child->metaObject()->className()).find("GuiRunner") != std::string::npos)
        runner = child;
    }
    const QStringList worlds = gz::gui::worldNames();
    if (!runner || worlds.empty())
      return;
    const std::string reply =
      "/arena/viewport/" + std::to_string(gz::gui::App()->applicationPid()) + "/full_state";
    if (!this->gzNode.Advertise(reply, &ViewportCameraPrivate::OnFullState, this))
      return;
    std::lock_guard<std::mutex> lock(this->mutex);
    this->guiRunner = runner;
    this->stateReplySrv = reply;
    this->stateAsyncSrv = "/world/" + worlds[0].toStdString() + "/state_async";
  }

  // The server's full state for a gated capture: hand it to the GUI runner the way
  // its own subscription would, then let the capture settle and grab.
  void OnFullState(const gz::msgs::SerializedStepMap & _msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    if (this->captureStage != CaptureStage::AwaitState || !this->guiRunner)
      return;
    const auto & stamp = _msg.stats().sim_time();
    const auto simTime = std::chrono::seconds(stamp.sec()) + std::chrono::nanoseconds(stamp.nsec());
    if (simTime + kCaptureTolerance < this->captureMinSimTime)
    {
      this->captureStage = CaptureStage::AwaitTime;  // step not applied yet, ask again
      return;
    }
    QMetaObject::invokeMethod(
      this->guiRunner, "OnStateQt", Qt::QueuedConnection, Q_ARG(msgs::SerializedStepMap, _msg));
    this->captureStage = CaptureStage::Settle;
  }

  // ROS, owned by the spin thread.
  rclcpp::Node::SharedPtr ros;
  rclcpp::Service<SetView>::SharedPtr setViewSrv;
  rclcpp::Service<SetReferenceFrame>::SharedPtr setReferenceFrameSrv;
  rclcpp::Service<SetProjection>::SharedPtr setProjectionSrv;
  rclcpp::Service<SetCutaway>::SharedPtr setCutawaySrv;
  rclcpp::Service<Capture>::SharedPtr captureSrv;
  rclcpp::Subscription<ViewportView>::SharedPtr viewSub;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr posePub;
  // A tracked name that is no ECM entity is looked up as a TF frame in map (= world).
  std::shared_ptr<tf2_ros::Buffer> tfBuffer;
  std::shared_ptr<tf2_ros::TransformListener> tfListener;
  std::thread spinThread;
  std::atomic<bool> stopSpin{false};

  // User-camera handle, resolved lazily on the render thread.
  gz::rendering::CameraPtr camera;

  // Desired view and reference frame, guarded by mutex.
  std::mutex mutex;
  bool oneShot{false};                 // a set_view placement to apply once, then release
  bool streaming{false};               // cmd_view is driving the camera continuously
  bool localSet{false};                // a local pose has been provided at least once
  std::chrono::steady_clock::time_point lastView;  // arrival time of the last cmd_view
  gz::math::Pose3d localPose;          // set_view's one-shot local pose
  bool worldOrientation{false};        // keep the aim world-stable (one-shot path)
  std::deque<Keyframe> viewBuffer;     // streamed keyframes, interpolated by time
  std::optional<double> pendingFov;
  std::optional<double> pendingClipNear;
  std::optional<gz::rendering::CameraProjectionType> pendingProjection;
  double defaultClipNear{0.0};        // the user camera's own near clip, read when found

  std::string refEntity;               // tracked entity, empty -> constant refPose
  std::string warnedEntity;            // last entity logged as missing (warn once)
  gz::math::Pose3d refPose;            // constant reference (origin by default)
  uint8_t refMode{SetReferenceFrame::Request::FULL};
  std::optional<gz::math::Pose3d> refTargetPose;  // entity world pose, sampled in Update

  // Latest UpdateInfo.simTime, sampled every Update. Gates capture on min_sim_time.
  std::chrono::steady_clock::duration latestSimTime{0};

  // Capture handshake: the service fills the request and waits on captureCv for
  // the render thread to render the pose and hand back the pixels.
  std::condition_variable captureCv;
  bool captureRequested{false};
  bool captureDone{false};
  gz::math::Pose3d captureLocal;       // local pose to snap to for the grab
  bool captureWorldOrientation{false};
  double captureFov{0.0};
  double captureClipNear{0.0};
  std::chrono::steady_clock::duration captureMinSimTime{0};  // defer until latestSimTime reaches this
  enum class CaptureStage { AwaitTime, AwaitState, Settle };
  CaptureStage captureStage{CaptureStage::AwaitTime};  // progress of a gated capture
  unsigned int captureSettle{0};       // renders left once the full state reached the GUI
  QObject * guiRunner{nullptr};        // gz-sim's GuiRunner, found in Update
  gz::transport::Node gzNode;
  std::string stateReplySrv;           // our one-way service the server sends full states to
  std::string stateAsyncSrv;           // /world/<name>/state_async
  bool captureOk{false};
  std::string captureMsg;
  sensor_msgs::msg::Image captureImage;

  int cutawayDepth{0};                 // wall layers hidden along each line of sight
  std::shared_ptr<const Walls> walls;  // latest scan, replaced when the wall models changed
  std::condition_variable wallsCv;     // wakes set_cutaway once the walls are known

  // Update only.
  std::chrono::steady_clock::time_point wallsScanned;

  // Render-thread only.
  std::optional<CutawayState> appliedCutaway;
  std::unordered_map<gz::sim::Entity, unsigned int> wallVisuals;  // rendering ids of the wall models
  std::unordered_set<gz::sim::Entity> hiddenModels;
  std::optional<gz::math::Pose3d> appliedPose;
  unsigned int frameCount{0};
};

ViewportCamera::ViewportCamera()
  : dataPtr(std::make_unique<ViewportCameraPrivate>())
{
}

ViewportCamera::~ViewportCamera()
{
  this->dataPtr->stopSpin = true;
  if (this->dataPtr->spinThread.joinable())
    this->dataPtr->spinThread.join();
}

void ViewportCamera::LoadConfig(const tinyxml2::XMLElement * _pluginElem)
{
  if (this->title.empty())
    this->title = "Viewport camera";

  // Render events arrive through the main-window event stream.
  auto * mainWindow = gz::gui::App()->findChild<gz::gui::MainWindow *>();
  mainWindow->installEventFilter(this);

  if (_pluginElem != nullptr)
  {
    if (const auto * windowTitle = _pluginElem->FirstChildElement("window_title"))
      mainWindow->QuickWindow()->setProperty("title", windowTitle->GetText());
  }

  if (!rclcpp::ok())
    rclcpp::init(0, nullptr);
  this->dataPtr->ros = std::make_shared<rclcpp::Node>("arena_viewport_camera");

  this->dataPtr->setViewSrv = this->dataPtr->ros->create_service<SetView>(
    "/arena/viewport/set_view",
    [this](const std::shared_ptr<SetView::Request> _req,
        std::shared_ptr<SetView::Response> _res)
    {
      const gz::math::Vector3d eye(_req->eye.x, _req->eye.y, _req->eye.z);
      const gz::math::Vector3d target(_req->target.x, _req->target.y, _req->target.z);
      {
        std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
        this->dataPtr->localPose = gz::math::Pose3d(eye, LookAt(eye, target));
        this->dataPtr->worldOrientation = false;
        this->dataPtr->oneShot = true;
        this->dataPtr->streaming = false;
        this->dataPtr->localSet = true;
        if (_req->fov > 0.0)
          this->dataPtr->pendingFov = _req->fov;
        if (_req->clip_near != 0.0)
          this->dataPtr->pendingClipNear = _req->clip_near;
      }
      _res->success = true;
      _res->message = "ok";
    });

  this->dataPtr->setReferenceFrameSrv =
    this->dataPtr->ros->create_service<SetReferenceFrame>(
      "/arena/viewport/set_reference_frame",
      [this](const std::shared_ptr<SetReferenceFrame::Request> _req,
          std::shared_ptr<SetReferenceFrame::Response> _res)
      {
        std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
        if (!_req->entity.empty())
        {
          this->dataPtr->refEntity = _req->entity;
          this->dataPtr->refMode = _req->mode;
          this->dataPtr->refTargetPose.reset();
          _res->message = "tracking " + _req->entity;
        }
        else if (_req->has_pose)
        {
          this->dataPtr->refEntity.clear();
          this->dataPtr->refPose = ReduceReference(ToPose(_req->pose), _req->mode);
          this->dataPtr->refMode = SetReferenceFrame::Request::FULL;
          this->dataPtr->refTargetPose.reset();
          _res->message = "constant reference set";
        }
        else
        {
          // Latch: freeze the reference at its current world pose so the camera
          // stays put, leaving the local offset untouched.
          const gz::math::Pose3d current = this->dataPtr->refEntity.empty()
            ? this->dataPtr->refPose
            : ReduceReference(
                this->dataPtr->refTargetPose.value_or(this->dataPtr->refPose),
                this->dataPtr->refMode);
          this->dataPtr->refEntity.clear();
          this->dataPtr->refPose = current;
          this->dataPtr->refMode = SetReferenceFrame::Request::FULL;
          this->dataPtr->refTargetPose.reset();
          _res->message = "latched current pose";
        }
        _res->success = true;
      });

  this->dataPtr->setProjectionSrv = this->dataPtr->ros->create_service<SetProjection>(
    "/arena/viewport/set_projection",
    [this](const std::shared_ptr<SetProjection::Request> _req,
        std::shared_ptr<SetProjection::Response> _res)
    {
      gz::rendering::CameraProjectionType type;
      if (_req->projection == "perspective")
        type = gz::rendering::CPT_PERSPECTIVE;
      else if (_req->projection == "orthographic")
        type = gz::rendering::CPT_ORTHOGRAPHIC;
      else
      {
        _res->success = false;
        _res->message = "projection must be 'perspective' or 'orthographic'";
        return;
      }
      {
        std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
        this->dataPtr->pendingProjection = type;
      }
      _res->success = true;
      _res->message = "ok";
    });

  this->dataPtr->setCutawaySrv = this->dataPtr->ros->create_service<SetCutaway>(
    "/arena/viewport/set_cutaway",
    [this](const std::shared_ptr<SetCutaway::Request> _req,
        std::shared_ptr<SetCutaway::Response> _res)
    {
      std::unique_lock<std::mutex> lock(this->dataPtr->mutex);
      this->dataPtr->cutawayDepth = static_cast<int>(
        std::min<uint32_t>(_req->depth, std::numeric_limits<int>::max()));
      if (_req->depth == 0)
        this->dataPtr->walls.reset();
      _res->success = _req->depth == 0 || this->dataPtr->wallsCv.wait_for(
        lock, 5s, [this] {return this->dataPtr->walls != nullptr;});
      _res->message = _res->success ? "ok" : "the GUI has not read the scene's walls yet";
    });

  // Deep queue: every keyframe must reach the buffer, not just the latest one.
  this->dataPtr->viewSub = this->dataPtr->ros->create_subscription<ViewportView>(
    "/arena/viewport/cmd_view",
    rclcpp::QoS(rclcpp::KeepLast(64)).best_effort(),
    [this](const ViewportView::SharedPtr _msg)
    {
      Keyframe kf;
      kf.time = rclcpp::Time(_msg->target_time);
      kf.local = ToPose(_msg->pose);
      kf.worldOrientation = _msg->world_orientation;
      kf.fov = _msg->fov;
      kf.clipNear = _msg->clip_near;
      std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
      this->dataPtr->viewBuffer.push_back(kf);
      this->dataPtr->streaming = true;
      this->dataPtr->lastView = std::chrono::steady_clock::now();
      this->dataPtr->localSet = true;
    });

  this->dataPtr->captureSrv = this->dataPtr->ros->create_service<Capture>(
    "/arena/viewport/capture",
    [this](const std::shared_ptr<Capture::Request> _req,
        std::shared_ptr<Capture::Response> _res)
    {
      std::unique_lock<std::mutex> lock(this->dataPtr->mutex);
      this->dataPtr->captureLocal = ToPose(_req->pose);
      this->dataPtr->captureWorldOrientation = _req->world_orientation;
      this->dataPtr->captureFov = _req->fov;
      this->dataPtr->captureClipNear = _req->clip_near;
      this->dataPtr->captureMinSimTime = ToDuration(_req->min_sim_time);
      this->dataPtr->captureStage = ViewportCameraPrivate::CaptureStage::AwaitTime;
      this->dataPtr->captureSettle = kCaptureSettleRenders;
      this->dataPtr->captureDone = false;
      this->dataPtr->captureRequested = true;
      // Block this service call until the render thread renders the pose and
      // fills the pixels (or give up if the GUI never renders). Longer than the
      // 5s render-only wait to also cover a step + state-propagation delay when
      // min_sim_time holds the capture back.
      const bool ready = this->dataPtr->captureCv.wait_for(
        lock, 15s, [this] { return this->dataPtr->captureDone; });
      if (!ready)
      {
        this->dataPtr->captureRequested = false;
        _res->success = false;
        _res->message = "capture timed out (is the GUI rendering, or is min_sim_time not yet reached?)";
        return;
      }
      _res->success = this->dataPtr->captureOk;
      _res->message = this->dataPtr->captureMsg;
      _res->image = this->dataPtr->captureImage;
    });

  this->dataPtr->posePub =
    this->dataPtr->ros->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/arena/viewport/camera_pose", rclcpp::QoS(10));

  this->dataPtr->tfBuffer =
    std::make_shared<tf2_ros::Buffer>(this->dataPtr->ros->get_clock());
  this->dataPtr->tfListener = std::make_shared<tf2_ros::TransformListener>(
    *this->dataPtr->tfBuffer, this->dataPtr->ros, false);

  this->dataPtr->spinThread =
    std::thread(&ViewportCameraPrivate::SpinLoop, this->dataPtr.get());
}

// World pose of a TF frame, nullopt while the transform is unknown.
std::optional<gz::math::Pose3d> ViewportCamera::TfPose(const std::string & _frame) const
{
  geometry_msgs::msg::TransformStamped tf;
  try
  {
    tf = this->dataPtr->tfBuffer->lookupTransform(kPoseFrame, _frame, tf2::TimePointZero);
  }
  catch (const tf2::TransformException &)
  {
    return std::nullopt;
  }
  const auto & t = tf.transform.translation;
  const auto & q = tf.transform.rotation;
  return gz::math::Pose3d(t.x, t.y, t.z, q.w, q.x, q.y, q.z);
}

void ViewportCamera::Update(
  const gz::sim::UpdateInfo & _info, gz::sim::EntityComponentManager & _ecm)
{
  std::string entity;
  {
    std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    this->dataPtr->latestSimTime = _info.simTime;
    entity = this->dataPtr->refEntity;
  }
  this->dataPtr->FindGuiRunner();
  this->ScanWalls(_ecm);
  if (entity.empty())
    return;

  // A scene entity by name first, else a TF frame.
  std::optional<gz::math::Pose3d> pose;
  const gz::sim::Entity e =
    _ecm.EntityByComponents(gz::sim::components::Name(entity));
  if (e != gz::sim::kNullEntity)
    pose = gz::sim::worldPose(e, _ecm);
  else
    pose = this->TfPose(entity);
  if (!pose)
  {
    if (this->dataPtr->warnedEntity != entity)
    {
      this->dataPtr->warnedEntity = entity;
      RCLCPP_WARN(
        this->dataPtr->ros->get_logger(),
        "tracked entity '%s' is neither a scene entity nor a TF frame; camera holds the world frame",
        entity.c_str());
    }
    return;
  }
  this->dataPtr->warnedEntity.clear();

  std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
  this->dataPtr->refTargetPose = *pose;
}

void ViewportCamera::ScanWalls(const gz::sim::EntityComponentManager & _ecm)
{
  {
    std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    const auto now = std::chrono::steady_clock::now();
    if (this->dataPtr->cutawayDepth == 0 ||
      (this->dataPtr->walls && now - this->dataPtr->wallsScanned < kWallScanPeriod))
      return;
    this->dataPtr->wallsScanned = now;
  }

  auto found = std::make_shared<Walls>();
  std::unordered_map<std::string, int> indices;
  std::unordered_map<gz::sim::Entity, int> solid;
  const auto addModel = [&](const std::string & _wall, gz::sim::Entity _model)
  {
    const int index = indices.try_emplace(_wall, static_cast<int>(indices.size())).first->second;
    if (index == static_cast<int>(found->models.size()))
      found->models.emplace_back();
    found->models[index].push_back(_model);
    return index;
  };
  _ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
    [&](const gz::sim::Entity & _model, const gz::sim::components::Model *,
        const gz::sim::components::Name * _name)
    {
      const std::optional<std::string> wall = WallOf(_name->Data());
      if (wall)
      {
        const int index = addModel(*wall, _model);
        if (*wall == _name->Data())
          solid.emplace(_model, index);
      }
      return true;
    });
  _ecm.Each<gz::sim::components::Visual, gz::sim::components::Name, gz::sim::components::Geometry>(
    [&](const gz::sim::Entity & _visual, const gz::sim::components::Visual *,
        const gz::sim::components::Name * _name, const gz::sim::components::Geometry * _geometry)
    {
      const std::optional<gz::math::Vector3d> size = BoxSize(_geometry->Data());
      if (!size)
        return true;
      const gz::sim::Entity model = _ecm.ParentEntity(_ecm.ParentEntity(_visual));
      if (_name->Data() == kInWallVisual)
        solid.emplace(model, addModel(std::to_string(model), model));
      const auto wall = solid.find(model);
      if (wall == solid.end())
        return true;
      const gz::math::Pose3d pose = gz::sim::worldPose(_visual, _ecm);
      found->boxes.push_back({
        ToArray(pose.Pos()),
        {ToArray(pose.Rot().XAxis()), ToArray(pose.Rot().YAxis()), ToArray(pose.Rot().ZAxis())},
        ToArray(*size / 2.0), wall->second});
      return true;
    });
  {
    std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    const std::shared_ptr<const Walls> & known = this->dataPtr->walls;
    if (!known || known->models != found->models || !SameBoxes(known->boxes, found->boxes))
      this->dataPtr->walls = std::move(found);
  }
  this->dataPtr->wallsCv.notify_all();
}

void ViewportCamera::ApplyCutaway()
{
  const gz::rendering::CameraPtr & camera = this->dataPtr->camera;
  CutawayState state{camera->WorldPose(), camera->ProjectionMatrix()};
  {
    std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    state.depth = this->dataPtr->cutawayDepth;
    state.walls = this->dataPtr->walls;
  }
  std::unordered_set<gz::sim::Entity> & applied = this->dataPtr->hiddenModels;
  if ((state.depth == 0 && applied.empty()) || this->dataPtr->appliedCutaway == state)
    return;

  std::unordered_set<gz::sim::Entity> hidden;
  if (state.walls && state.depth > 0)
  {
    const gz::math::Quaterniond & rot = state.pose.Rot();
    const viewport_cutaway::View view{
      ToArray(state.pose.Pos()), ToArray(rot.XAxis()), ToArray(rot.YAxis()), ToArray(rot.ZAxis()),
      1.0 / std::abs(state.projection(0, 0)), 1.0 / std::abs(state.projection(1, 1)),
      camera->ProjectionType() == gz::rendering::CPT_ORTHOGRAPHIC};
    for (const int wall : viewport_cutaway::hidden_walls(view, state.walls->boxes, state.depth))
      hidden.insert(state.walls->models[wall].begin(), state.walls->models[wall].end());
  }

  const gz::rendering::ScenePtr scene = camera->Scene();
  std::unordered_map<gz::sim::Entity, unsigned int> & visuals = this->dataPtr->wallVisuals;
  if (std::any_of(hidden.begin(), hidden.end(),
    [&visuals](gz::sim::Entity _model) {return !visuals.count(_model);}))
  {
    visuals.clear();
    for (unsigned int i = 0; i < scene->VisualCount(); ++i)
    {
      const gz::rendering::VisualPtr visual = scene->VisualByIndex(i);
      const gz::rendering::Variant data = visual->UserData("gazebo-entity");
      if (const auto * entity = std::get_if<uint64_t>(&data))
        visuals.emplace(*entity, visual->Id());
    }
  }
  const auto setVisible = [&](gz::sim::Entity _model, bool _visible)
  {
    const auto it = visuals.find(_model);
    const gz::rendering::VisualPtr visual =
      it == visuals.end() ? nullptr : scene->VisualById(it->second);
    if (visual)
      visual->SetVisible(_visible);
    return visual != nullptr;
  };
  for (const gz::sim::Entity model : applied)
  {
    if (!hidden.count(model))
      setVisible(model, true);
  }
  // A model whose visual is not in the render scene yet is tried again next frame.
  bool complete = true;
  for (auto it = hidden.begin(); it != hidden.end();)
  {
    if (applied.count(*it) || setVisible(*it, false))
    {
      ++it;
      continue;
    }
    complete = false;
    it = hidden.erase(it);
  }
  applied = std::move(hidden);
  this->dataPtr->appliedCutaway = complete ? std::make_optional(state) : std::nullopt;
}

bool ViewportCamera::eventFilter(QObject * _obj, QEvent * _event)
{
  if (_event->type() == gz::gui::events::Render::kType)
  {
    this->RefreshCamera();
    if (this->dataPtr->camera)
    {
      this->ApplyToCamera();
      this->ApplyCutaway();
      this->MaybeCapture();
    }
  }
  return QObject::eventFilter(_obj, _event);
}

void ViewportCamera::RefreshCamera()
{
  if (this->dataPtr->camera)
    return;
  gz::rendering::ScenePtr scene = gz::rendering::sceneFromFirstRenderEngine();
  if (!scene)
    return;
  for (unsigned int i = 0; i < scene->NodeCount(); ++i)
  {
    auto cam = std::dynamic_pointer_cast<gz::rendering::Camera>(
      scene->NodeByIndex(i));
    if (!cam)
      continue;
    gz::rendering::Variant flag = cam->UserData("user-camera");
    const bool * isUser = std::get_if<bool>(&flag);
    if (isUser && *isUser)
    {
      this->dataPtr->camera = cam;
      this->dataPtr->defaultClipNear = cam->NearClipPlane();
      return;
    }
  }
}

void ViewportCamera::ApplyToCamera()
{
  const rclcpp::Time now = this->dataPtr->ros->now();
  bool oneShot = false;
  bool streaming = false;
  bool localSet = false;
  gz::math::Pose3d localPose;
  bool worldOrientation = false;
  double sampledFov = 0.0;
  double sampledClipNear = 0.0;
  std::optional<double> pendingFov;
  std::optional<double> pendingClipNear;
  std::optional<gz::rendering::CameraProjectionType> pendingProjection;
  std::string refEntity;
  gz::math::Pose3d refPose;
  uint8_t refMode = SetReferenceFrame::Request::FULL;
  std::optional<gz::math::Pose3d> refTargetPose;
  {
    std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    oneShot = this->dataPtr->oneShot;
    this->dataPtr->oneShot = false;
    // Drop keyframes fully in the past, keeping the one bracketing `now`.
    while (this->dataPtr->viewBuffer.size() > 1 &&
      this->dataPtr->viewBuffer[1].time <= now)
      this->dataPtr->viewBuffer.pop_front();
    streaming = this->dataPtr->streaming;
    if (streaming &&
      std::chrono::steady_clock::now() - this->dataPtr->lastView > kStreamTimeout)
    {
      this->dataPtr->streaming = false;  // stream went quiet: release to manual
      streaming = false;
    }
    localSet = this->dataPtr->localSet;
    if (oneShot)
    {
      localPose = this->dataPtr->localPose;
      worldOrientation = this->dataPtr->worldOrientation;
    }
    else
    {
      SampleBuffer(
        this->dataPtr->viewBuffer, now, localPose, worldOrientation, sampledFov, sampledClipNear);
    }
    std::swap(pendingFov, this->dataPtr->pendingFov);
    std::swap(pendingClipNear, this->dataPtr->pendingClipNear);
    std::swap(pendingProjection, this->dataPtr->pendingProjection);
    refEntity = this->dataPtr->refEntity;
    refPose = this->dataPtr->refPose;
    refMode = this->dataPtr->refMode;
    refTargetPose = this->dataPtr->refTargetPose;
  }

  const gz::rendering::CameraPtr & camera = this->dataPtr->camera;
  if (pendingProjection)
    camera->SetProjectionType(*pendingProjection);
  if (pendingFov)
    camera->SetHFOV(gz::math::Angle(*pendingFov));
  else if (sampledFov > 0.0)
    camera->SetHFOV(gz::math::Angle(sampledFov));
  this->ApplyClipNear(pendingClipNear ? *pendingClipNear : streaming ? sampledClipNear : 0.0);

  // Resolve the reference world pose. A tracked entity that isn't sampled yet
  // (still spawning, or a wrong name) falls back to the world origin so the shot
  // plays in world frame instead of freezing.
  const gz::math::Pose3d ref =
    ResolveReference(refEntity, refPose, refMode, refTargetPose);

  // Persist-follow state: tracking a resolved entity with no live stream. If the
  // user grabs the camera (its pose drifts from what we last set), drop the track
  // so they keep control until they start a new shot.
  const bool followOnly = refTargetPose && localSet && !streaming && !oneShot;
  if (followOnly && this->dataPtr->appliedPose &&
    Moved(camera->WorldPose(), *this->dataPtr->appliedPose))
  {
    {
      std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
      this->dataPtr->refEntity.clear();
      this->dataPtr->refPose = gz::math::Pose3d::Zero;
      this->dataPtr->refMode = SetReferenceFrame::Request::FULL;
      this->dataPtr->refTargetPose.reset();
    }
    refTargetPose.reset();
  }

  // Drive while a one-shot placement is pending, the stream is live, or a tracked
  // entity is resolved, a one-shot set_view applies once and then releases. An
  // unresolved track (missing or late entity) does not drive on its own, so a
  // finished stream still releases the camera to manual control.
  const bool drive = oneShot || streaming || (refTargetPose && localSet);
  if (drive)
  {
    // The buffer already interpolates, so apply the composed pose directly.
    this->dataPtr->appliedPose = ComposeWorld(ref, localPose, worldOrientation);
    camera->SetWorldPose(*this->dataPtr->appliedPose);
  }
  else
  {
    // not driving (released to manual): forget the applied pose so the next
    // drive snaps from the camera's current pose instead of a stale one.
    this->dataPtr->appliedPose.reset();
  }

  if (++this->dataPtr->frameCount % kPublishEveryNFrames == 0)
  {
    const gz::math::Pose3d pose = camera->WorldPose();
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = this->dataPtr->ros->now();
    msg.header.frame_id = kPoseFrame;
    msg.pose.position.x = pose.Pos().X();
    msg.pose.position.y = pose.Pos().Y();
    msg.pose.position.z = pose.Pos().Z();
    msg.pose.orientation.w = pose.Rot().W();
    msg.pose.orientation.x = pose.Rot().X();
    msg.pose.orientation.y = pose.Rot().Y();
    msg.pose.orientation.z = pose.Rot().Z();
    this->dataPtr->posePub->publish(msg);
  }
}

void ViewportCamera::ApplyClipNear(double _clipNear)
{
  if (_clipNear == 0.0)
    return;
  this->dataPtr->camera->SetNearClipPlane(
    _clipNear > 0.0 ? _clipNear : this->dataPtr->defaultClipNear);
}

void ViewportCamera::MaybeCapture()
{
  gz::math::Pose3d local;
  bool worldOrientation = false;
  double fov = 0.0;
  double clipNear = 0.0;
  std::string refEntity;
  gz::math::Pose3d refPose;
  uint8_t refMode = SetReferenceFrame::Request::FULL;
  std::optional<gz::math::Pose3d> refTargetPose;
  bool requestState = false;
  bool wait = false;
  {
    std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    if (!this->dataPtr->captureRequested)
      return;
    // A gated capture pulls the server's state and reads the sim time off the reply:
    // the GUI's own time only moves with the throttled state feed. Without a runner
    // to hand the state to, defer until that feed catches up.
    const bool pull = this->dataPtr->guiRunner && !this->dataPtr->stateAsyncSrv.empty();
    if (!pull && this->dataPtr->latestSimTime + kCaptureTolerance < this->dataPtr->captureMinSimTime)
      return;
    if (this->dataPtr->captureMinSimTime.count() > 0)
    {
      using Stage = ViewportCameraPrivate::CaptureStage;
      if (this->dataPtr->captureStage == Stage::AwaitTime)
      {
        requestState = pull;
        this->dataPtr->captureStage = pull ? Stage::AwaitState : Stage::Settle;
      }
      if (this->dataPtr->captureStage == Stage::AwaitState)
      {
        wait = true;
      }
      else if (this->dataPtr->captureSettle > 0)
      {
        --this->dataPtr->captureSettle;
        wait = true;
      }
    }
    local = this->dataPtr->captureLocal;
    worldOrientation = this->dataPtr->captureWorldOrientation;
    fov = this->dataPtr->captureFov;
    clipNear = this->dataPtr->captureClipNear;
    refEntity = this->dataPtr->refEntity;
    refPose = this->dataPtr->refPose;
    refMode = this->dataPtr->refMode;
    refTargetPose = this->dataPtr->refTargetPose;
  }
  if (requestState)
  {
    gz::msgs::StringMsg req;
    req.set_data(this->dataPtr->stateReplySrv);
    this->dataPtr->gzNode.Request(this->dataPtr->stateAsyncSrv, req);
  }
  if (wait)
    return;

  // Snap to the requested pose in the active reference frame, exactly as the live
  // drive composes it, then render that frame and read the pixels back.
  const gz::math::Pose3d world = ComposeWorld(
    ResolveReference(refEntity, refPose, refMode, refTargetPose), local, worldOrientation);
  const gz::rendering::CameraPtr & camera = this->dataPtr->camera;
  camera->SetWorldPose(world);
  if (fov > 0.0)
    camera->SetHFOV(gz::math::Angle(fov));
  this->ApplyClipNear(clipNear);
  this->ApplyCutaway();

  sensor_msgs::msg::Image image;
  bool ok = false;
  std::string message = "camera produced no readable frame";
  gz::rendering::Image frame = camera->CreateImage();
  camera->Capture(frame);
  const unsigned int w = camera->ImageWidth();
  const unsigned int h = camera->ImageHeight();
  const unsigned int pixels = w * h;
  const unsigned char * src = frame.Data<unsigned char>();
  const unsigned int channels = pixels ? frame.MemorySize() / pixels : 0;
  if (src && channels >= 3)
  {
    image.width = w;
    image.height = h;
    image.encoding = "rgb8";
    image.step = w * 3;
    image.data.resize(static_cast<std::size_t>(pixels) * 3);
    for (unsigned int p = 0; p < pixels; ++p)  // copy RGB, dropping any alpha
    {
      image.data[p * 3 + 0] = src[p * channels + 0];
      image.data[p * 3 + 1] = src[p * channels + 1];
      image.data[p * 3 + 2] = src[p * channels + 2];
    }
    {
      std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
      image.header.stamp = rclcpp::Time(std::chrono::nanoseconds(this->dataPtr->latestSimTime).count());
    }
    image.header.frame_id = kPoseFrame;
    ok = true;
    message = "ok";
  }

  // Keep appliedPose consistent so a later live drive resumes without a jump.
  this->dataPtr->appliedPose = world;
  {
    std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    this->dataPtr->captureImage = std::move(image);
    this->dataPtr->captureOk = ok;
    this->dataPtr->captureMsg = std::move(message);
    this->dataPtr->captureRequested = false;
    this->dataPtr->captureDone = true;
  }
  this->dataPtr->captureCv.notify_all();
}

}  // namespace arena_gz_plugins

GZ_ADD_PLUGIN(
  arena_gz_plugins::ViewportCamera,
  gz::gui::Plugin)
