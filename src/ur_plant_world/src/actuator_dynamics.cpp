// Copyright 2026 Qingyu Geng
//
// Port of the Octave reference model (octave/actuator/):
//   foc_loop.m      -> StepJoint's PI + decoupling + one-sample delay
//   inverter.m      -> dead-time in d-q + bus state (shared, diode-isolated)
//   pmsm.m          -> RK4Electrical (d-q ODE)
//   two_mass.m      -> rotor side of RK4Electrical / RK4Mechanical
//   sense_current.m -> measurement model (midpoint average + ADC + bias)
//   params*.m       -> plant_config.yaml `actuator:` table
// DART owns the LINK side; the plugin applies the resolved joint torque by
// overwriting JointForceCmd (PreUpdate runs after gz_ros2_control — the
// plugin is declared after it in the URDF).
#include "ur_plant_world/actuator_dynamics.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gz/common/Console.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/Name.hh>
#include <sdf/Element.hh>
#include <yaml-cpp/yaml.h>

namespace ur_plant_world
{
namespace
{
constexpr char kTopicPrefix[] = "/plant/actuator/";
constexpr double kTwoPiOver3 = 2.0943951023931953;  // 2*pi/3
}  // namespace

void ActuatorDynamics::Configure(const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &/*_eventMgr*/)
{
  // Model-attached plugin: _entity is the robot model.
  if (_sdf->HasElement("actuator_model"))
  {
    actuatorModel_ = _sdf->Get<std::string>("actuator_model");
    sdfModelSet_ = true;
  }
  if (_sdf->HasElement("log_period"))
    logPeriod_ = _sdf->Get<double>("log_period");

  auto jointEntities = _ecm.ChildrenByComponents(
      _entity, gz::sim::components::Joint());
  for (const gz::sim::Entity &jointEntity : jointEntities)
  {
    const auto *jointType =
        _ecm.Component<gz::sim::components::JointType>(jointEntity);
    if (jointType && jointType->Data() == sdf::JointType::FIXED)
      continue;  // skip the world -> base_link joint
    auto nameComp = _ecm.Component<gz::sim::components::Name>(jointEntity);
    if (!nameComp)
      continue;
    JointActuator j;
    j.jointEntity = jointEntity;
    j.name = nameComp->Data();
    joints_.push_back(std::move(j));
  }

  // Parameter source: plant_config.yaml, resolved via ament unless the SDF
  // block overrides it.
  std::string configPath;
  if (_sdf->HasElement("config_file"))
    configPath = _sdf->Get<std::string>("config_file");
  else
    configPath = ament_index_cpp::get_package_share_directory(
                     "ur_plant_description") +
                 "/config/plant_config.yaml";
  if (!LoadConfig(configPath))
  {
    gzerr << "ur_plant_world::ActuatorDynamics: config load failed ("
          << configPath << "); plugin inert\n";
    joints_.clear();
    return;
  }

  // Joint state is read from the ECM (JointPosition/JointVelocity) — the
  // gz-sim plugin-facing state interface. The physics-API read attempt
  // (2026-12-01 workaround) was rolled back on 2026-12-02: the live
  // physics engine is not reachable from a plugin, and a freshly loaded
  // engine instance has an empty world.

  // State publishers + per-joint effort override subscriptions.
  pubBusVoltage_ =
      node_.Advertise<gz::msgs::Double>(std::string(kTopicPrefix) +
                                        "bus_voltage");
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    auto &j = joints_[i];
    const std::string base = std::string(kTopicPrefix) + j.name;
    j.pubCurrent = node_.Advertise<gz::msgs::Vector3d>(base + "/motor_current");
    j.pubTorque = node_.Advertise<gz::msgs::Vector3d>(base + "/torque");
    j.pubWindup = node_.Advertise<gz::msgs::Double>(base + "/windup");
    j.pubMotorVelocity =
        node_.Advertise<gz::msgs::Double>(base + "/motor_velocity");
    j.pubJointPosition =
        node_.Advertise<gz::msgs::Double>(base + "/joint_position");
    j.pubJointVelocity =
        node_.Advertise<gz::msgs::Double>(base + "/joint_velocity");
    node_.Subscribe(base + "/effort_override",
        &ActuatorDynamics::OnEffortOverride, this);
  }

  gzmsg << "ur_plant_world::ActuatorDynamics configured: actuator_model="
        << actuatorModel_ << ", joints=";
  for (std::size_t i = 0; i < joints_.size(); ++i)
    gzmsg << (i ? ", " : "[") << joints_[i].name;
  gzmsg << "]\n";
}

bool ActuatorDynamics::LoadConfig(const std::string &_path)
{
  YAML::Node act;
  try
  {
    act = YAML::LoadFile(_path)["actuator"];
  }
  catch (const YAML::Exception &e)
  {
    gzerr << "ActuatorDynamics: yaml error: " << e.what() << "\n";
    return false;
  }
  if (!act)
  {
    gzerr << "ActuatorDynamics: no 'actuator:' section in " << _path << "\n";
    return false;
  }

  if (act["model"] && !sdfModelSet_)
    actuatorModel_ = act["model"].as<std::string>();
  if (act["fsw"])
    dt_ = 1.0 / act["fsw"].as<double>();
  if (act["wc"])
    wc_ = act["wc"].as<double>();
  const double errR = act["id_err"]["R"].as<double>();
  const double errL = act["id_err"]["L"].as<double>();
  const double errKt = act["id_err"]["Kt"].as<double>();
  const double iMax = act["i_max"] ? act["i_max"].as<double>() : 20.0;

  if (act["bus"])
  {
    const YAML::Node b = act["bus"];
    bus_.Vdc = b["Vdc"].as<double>();
    bus_.Vsrc = b["Vsrc"].as<double>();
    bus_.Rsrc = b["Rsrc"].as<double>();
    bus_.C = b["C"].as<double>();
    bus_.tDt = b["t_dt"].as<double>();
    bus_.Vclamp = b["V_clamp"].as<double>();
    bus_.epsS = b["eps_s"].as<double>();
  }
  if (act["sense"])
  {
    sense_.iRange = act["sense"]["I_range"].as<double>();
    sense_.bias = act["sense"]["bias"].as<double>();
    sense_.rippleOn = act["sense"]["ripple_on"].as<bool>();
  }
  if (act["stiction"])
  {
    stictionRatio_ = act["stiction"]["ratio"].as<double>();
    stictionVs_ = act["stiction"]["vs"].as<double>();
  }
  if (act["vel_alpha"])
    velAlpha_ = act["vel_alpha"].as<double>();
  double kvM = 0.01;
  double brakeMaxM = 1.0;
  double tauFsG = 0.0032;
  if (act["speed_limit"])
  {
    kvM = act["speed_limit"]["k_vm"].as<double>();
    brakeMaxM = act["speed_limit"]["brake_max_m"].as<double>();
    derateBand_ = act["speed_limit"]["derate_band"].as<double>();
    const double fsBw = act["speed_limit"]["fs_bandwidth"]
                            ? act["speed_limit"]["fs_bandwidth"].as<double>()
                            : 50.0;
    tauFsG = 1.0 / (2.0 * 3.14159265358979323846 * fsBw);
  }

  for (auto &j : joints_)
  {
    const YAML::Node c = act["joints"][j.name];
    if (!c)
    {
      gzerr << "ActuatorDynamics: joint '" << j.name
            << "' missing in the actuator config\n";
      return false;
    }
    j.p = c["p"].as<double>();
    j.R = c["R"].as<double>();
    j.L = c["L"].as<double>();
    j.Kt = c["Kt"].as<double>();
    j.Jm = c["Jm"].as<double>();
    j.N = c["N"].as<double>();
    j.k0 = c["k0"].as<double>();
    j.k2 = c["k2"].as<double>();
    j.d = c["d"].as<double>();
    j.pC = c["pC"].as<double>();
    j.pv = c["pv"].as<double>();
    j.pvM = c["pv_m"].as<double>();
    j.pCM = c["pC_m"].as<double>();
    j.eps = c["eps"].as<double>();
    if (c["model"])
      j.model = c["model"].as<std::string>();
    j.iMax = iMax;
    j.tauFsMax = act["tau_fs_max"][j.name].as<double>();
    j.vMax = c["v_max"].as<double>();

    // Derived values (as in the Octave reference).
    j.lambda = j.Kt / (1.5 * j.p);
    // Controller belief: identification errors on the true parameters.
    j.Rhat = j.R * (1.0 + errR);
    j.Lhat = j.L * (1.0 + errL);
    j.Kthat = j.Kt * (1.0 + errKt);
    j.lambdahat = j.Kthat / (1.5 * j.p);
    j.kp = j.Lhat * wc_;
    j.ki = j.Rhat * wc_;
    j.wmMax = j.N * j.vMax;
    j.kvM = kvM;
    j.brakeMaxM = brakeMaxM;
    j.tauFsG = tauFsG;
  }
  return true;
}

void ActuatorDynamics::OnEffortOverride(const gz::msgs::Double &_msg,
    const gz::transport::MessageInfo &_info)
{
  for (auto &j : joints_)
  {
    if (_info.Topic() ==
        std::string(kTopicPrefix) + j.name + "/effort_override")
      j.effortOverride = _msg.data();  // NaN disables the override
  }
}

void ActuatorDynamics::PreUpdate(const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm)
{
  const double simTime =
      std::chrono::duration<double>(_info.simTime).count();
  const bool logNow = simTime - lastLogSimTime_ >= logPeriod_;

  // Publish the joint-side state (position + velocity) at the sim cadence
  // (the 10 kHz world step) in EVERY actuator model — the in-plant servo (plant_servo,
  // stage-2 true fix) and the twin consume these as ground truth, so the
  // feedback path must not depend on the actuator model.
  //
  // Position comes from the ECM JointPosition component. Velocity is
  // DIFFERENTIATED from that position with light EMA smoothing (T6.1),
  // never read from the ECM JointVelocity: DART's velocity limiter
  // saturates that component at the URDF velocity limit on the light
  // wrists (±pi junk on a physically still joint — see the stage-2
  // plan's wrist-velocity attribution, 2026-12-03).
  const double dtWorld = std::chrono::duration<double>(_info.dt).count();
  for (auto &j : joints_)
  {
    const auto *pos =
        _ecm.Component<gz::sim::components::JointPosition>(j.jointEntity);
    if (pos && !pos->Data().empty())
      j.thJObs = pos->Data()[0];
    if (!j.thJInit)
    {
      j.thJPrev = j.thJObs;
      j.thJInit = true;
    }
    else if (dtWorld > 0.0)
    {
      const double wRaw = (j.thJObs - j.thJPrev) / dtWorld;
      j.wJObs = velAlpha_ * wRaw + (1.0 - velAlpha_) * j.wJObs;
      j.thJPrev = j.thJObs;
    }
    gz::msgs::Double pMsg;
    pMsg.set_data(j.thJObs);
    j.pubJointPosition.Publish(pMsg);
    gz::msgs::Double vMsg;
    vMsg.set_data(j.wJObs);
    j.pubJointVelocity.Publish(vMsg);
  }

  if (actuatorModel_ == "l0")
  {
    if (logNow)
    {
      for (const auto &j : joints_)
      {
        double cmd = 0.0;
        const auto *forceCmd =
            _ecm.Component<gz::sim::components::JointForceCmd>(j.jointEntity);
        if (forceCmd && !forceCmd->Data().empty())
          cmd = forceCmd->Data()[0];
        gzdbg << "actuator l0 passthrough: '" << j.name << "' cmd=" << cmd
              << " Nm\n";
      }
      lastLogSimTime_ = simTime;
    }
    return;  // passthrough: the command flows to the physics unchanged
  }

  // Pre-read commands (effort override wins over the JTC) and DART state.
  std::vector<double> cmd(joints_.size()), thJ(joints_.size()),
      wJ(joints_.size());
  for (std::size_t i = 0; i < joints_.size(); ++i)
  {
    auto &j = joints_[i];
    cmd[i] = 0.0;
    const auto *forceCmd =
        _ecm.Component<gz::sim::components::JointForceCmd>(j.jointEntity);
    if (forceCmd && !forceCmd->Data().empty())
      cmd[i] = forceCmd->Data()[0];
    if (!std::isnan(j.effortOverride))
      cmd[i] = j.effortOverride;
    thJ[i] = j.thJObs;  // observed in the publish loop above
    wJ[i] = j.wJObs;    // differentiated true velocity (T6.1)
    if (!j.rotorInit && j.model != "l0")
    {
      j.thM = j.N * thJ[i];
      j.wM = j.N * wJ[i];
      j.rotorInit = true;
    }
  }

  // One integration step per PreUpdate: the world runs at the PWM
  // switching frequency (10 kHz), so the plugin steps once per world
  // step (the earlier 1 kHz world + 10 internal sub-steps is gone). All
  // joints step, then the shared bus integrates.
  double pTotal = 0.0;
  for (std::size_t i = 0; i < joints_.size(); ++i)
    if (joints_[i].model != "l0")
      pTotal += StepJoint(joints_[i], cmd[i], thJ[i], wJ[i], bus_);
  const double pSrc =
      std::max(0.0, bus_.Vsrc * (bus_.Vsrc - bus_.Vdc) / bus_.Rsrc);
  bus_.Vdc += (pSrc - pTotal) / bus_.Vdc / bus_.C * dt_;
  bus_.Vdc = std::min(std::max(bus_.Vdc, 0.0), bus_.Vclamp);

    // Resolved torque + measurement, then apply to the joint and publish.
    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
    auto &j = joints_[i];
    if (j.model == "l0")
    {
      // Per-joint l0 passthrough (wrist_3 — T6.3): no flexspline, no
      // friction, no rotor state — the command goes straight to DART
      // (Stage-1 behavior for this joint). The light wrist_3 link
      // sustains a flexspline-clamp relay hunting cycle under the full
      // L2 model (v = tau_fs_max / viscous ≈ 43 rad/s — see the stage-2
      // plan's T6 record); l0 removes the relay element entirely. The
      // joint-side state publishing above is shared by all models.
      j.tauFs = 0.0;
      j.tauJ = cmd[i];
      _ecm.SetComponentData<gz::sim::components::JointForceCmd>(
          j.jointEntity, std::vector<double>{j.tauJ});
      gz::msgs::Vector3d cMsg;
      cMsg.set_x(0.0);
      cMsg.set_y(0.0);
      j.pubCurrent.Publish(cMsg);
      gz::msgs::Vector3d tMsg;
      tMsg.set_x(0.0);
      tMsg.set_y(0.0);
      tMsg.set_z(j.tauJ);
      j.pubTorque.Publish(tMsg);
      gz::msgs::Double wMsg;
      wMsg.set_data(0.0);
      j.pubWindup.Publish(wMsg);
      gz::msgs::Double vMsg;
      vMsg.set_data(0.0);
      j.pubMotorVelocity.Publish(vMsg);
      if (logNow)
      {
        gzdbg << "actuator l0 passthrough: '" << j.name << "' cmd=" << cmd[i]
              << " Nm\n";
        lastLogSimTime_ = simTime;
      }
      continue;
    }
    const double phi = j.thM / j.N - thJ[i];
    const double phiDot = j.wM / j.N - wJ[i];
    // Physical sanity guards: the flexspline is a stiff spring, and an
    // uncontrolled windup transient saturates the electrical stage — the
    // clamped values keep every quantity finite (a NaN torque would
    // poison the physics engine).
    const double phiC = std::clamp(phi, -0.5, 0.5);
    const double phiDotC = std::clamp(phiDot, -50.0, 50.0);
    // Flexspline torque: the Maxwell-filtered spring force (state
    // tauFsFilt, integrated each PreUpdate — the gear's structural
    // bandwidth, T6.3) plus the instantaneous modal damping. The Maxwell
    // element is passive and consistent between the rotor EOM and the
    // torque applied to the link — no Newton violation, no relay.
    j.tauFs = j.tauFsFilt + j.d * phiDotC;
    // Stribeck stiction with a proper stick regime: below the breakaway
    // velocity the friction BALANCES the spring torque up to the static
    // limit (otherwise the light wrist joints free-drift at rest — the
    // smoothed Coulomb alone has no static friction); above it, the
    // classic Stribeck roll-off to the Coulomb level.
    const double pCs = stictionRatio_ * j.pC;
    double fric;
    if (std::abs(wJ[i]) < stictionVs_)
    {
      fric = std::clamp(j.tauFs, -pCs, pCs);
    }
    else
    {
      const double stribeck =
          j.pC + (pCs - j.pC) *
                     std::exp(-(wJ[i] / stictionVs_) * (wJ[i] / stictionVs_));
      fric = stribeck * std::tanh(wJ[i] / j.eps) + j.pv * wJ[i];
    }
      // The reported joint velocity is left to the physics (gz_ros2_control
      // reads the physics API, not this component — a write here could not
      // reach it). The velocity-limit garbage it produced for the light
      // joints is prevented at the source: the stick regime below keeps
      // the joints from drifting into the DART velocity limiter.
      j.tauJ = j.tauFs - fric - j.tauBrake;  // tauBrake inert while the
                                             // T6.3 brake is disabled

    // Never hand the physics a non-finite state: reset the joint and
    // apply zero torque for this iteration.
    if (!std::isfinite(j.tauJ) || !std::isfinite(j.wM) ||
        !std::isfinite(j.iq))
    {
      gzerr << "actuator: '" << j.name
            << "' non-finite state — resetting the joint\n";
      j.id = 0.0;
      j.iq = 0.0;
      j.intD = 0.0;
      j.intQ = 0.0;
      j.vdPrev = 0.0;
      j.vqPrev = 0.0;
      j.thM = j.N * thJ[i];
      j.wM = j.N * wJ[i];
      j.tauEm = 0.0;
      j.tauFs = 0.0;
      j.tauFsFilt = 0.0;
      j.tauJ = 0.0;
    }

    _ecm.SetComponentData<gz::sim::components::JointForceCmd>(
        j.jointEntity, std::vector<double>{j.tauJ});

      // Resolved torque is applied below; the joint-velocity state is
      // left to the physics (gz_ros2_control reads the physics API, not
      // the ECM component — a component write could not reach it).

    // Measurement: midpoint average + 12-bit ADC + bias (+ optional ripple).
    const double vMag = std::sqrt(j.vdPrev * j.vdPrev + j.vqPrev * j.vqPrev);
    const double mod =
        std::min(1.0, vMag / (bus_.Vdc / std::sqrt(3.0)));
    double rip = 0.0;
    if (sense_.rippleOn)
    {
      const double pp = bus_.Vdc * dt_ * mod / (8.0 * j.L);
      rip = pp / (2.0 * std::sqrt(3.0)) * normal_(rng_);
    }
    const double lsb = 2.0 * sense_.iRange / 4096.0;
    j.idMeasured = std::round((j.id + rip) / lsb) * lsb + sense_.bias;
    j.iqMeasured = std::round((j.iq + rip) / lsb) * lsb + sense_.bias;

    gz::msgs::Vector3d cMsg;
    cMsg.set_x(j.idMeasured);
    cMsg.set_y(j.iqMeasured);
    j.pubCurrent.Publish(cMsg);
    gz::msgs::Vector3d tMsg;
    tMsg.set_x(j.tauEm);
    tMsg.set_y(j.tauFs);
    tMsg.set_z(j.tauJ);
    j.pubTorque.Publish(tMsg);
    gz::msgs::Double wMsg;
    wMsg.set_data(phi);
    j.pubWindup.Publish(wMsg);
    gz::msgs::Double vMsg;
    vMsg.set_data(j.wM);
    j.pubMotorVelocity.Publish(vMsg);

    if (logNow)
    {
      gzdbg << "actuator: '" << j.name << "' cmd=" << cmd[i]
            << " Nm -> tau_fs=" << j.tauFs << " tau_j=" << j.tauJ
            << " i_q=" << j.iq << " windup=" << phi << " rad\n";
    }
  }
  gz::msgs::Double bMsg;
  bMsg.set_data(bus_.Vdc);
  pubBusVoltage_.Publish(bMsg);
  if (logNow)
    lastLogSimTime_ = simTime;
}

double ActuatorDynamics::StepJoint(JointActuator &j, double _tauJCmd,
    double _thJ, double _wJ, BusState &_bus)
{
  // Motor torque reference: joint effort reflected through the gearbox,
  // plus the motor-side friction feedforward (zero in the current config).
  const double tauMStar =
      _tauJCmd / j.N + (j.pCM * std::tanh(j.wM / j.eps) + j.pvM * j.wM);

  if (actuatorModel_ == "l1")
  {
    // Two-mass without the electrical stage: tau_em = tau_m*.
    j.tauEm = tauMStar;
    std::array<double, 3> x{j.thM, j.wM, j.tauFsFilt};
    x = RK4Mechanical(j, x, j.tauEm, _thJ, _wJ, dt_);
    j.thM = x[0];
    j.wM = x[1];
    j.tauFsFilt = x[2];
    return 0.0;  // no electrical power in l1
  }

  // FOC current loop: belief gains/decoupling, circular clamp at the
  // actual bus, one-sample computation delay.
  const double we = j.p * j.wM;
  double iqStar = tauMStar / j.Kthat;
  double idStar = 0.0;
  // T6.3 4a — rotor overspeed torque derating + joint-side brake:
  // DISABLED 2026-12-10 for the physics-engine A/B (the drive-side speed
  // enforcement is taken out of the loop while the engine question is
  // open). The L2 joints now run with the plain current reference and no
  // brake torque. Re-enable by un-commenting the block below.
  //const double overspeed = std::abs(j.wM) - j.wmMax;
  //if (overspeed > 0.0)
  //{
  //  // (the earlier reference/integrator-scaling derating is superseded)
  //  idStar = iqStar;                 // field weakening: redirect to d-axis
  //  iqStar = 0.0;                    // no q-current past N * v_max
  //  j.tauBrake = j.brakeMaxM * j.N;  // constant joint-side brake, ~101 Nm
  //}
  //else
  //{
  //  j.tauBrake = 0.0;
  //}
  j.tauBrake = 0.0;  // inert while the T6.3 brake is disabled
  const double eD = idStar - j.id;
  const double eQ = iqStar - j.iq;
  j.intD += j.ki * eD * dt_;
  j.intQ += j.ki * eQ * dt_;
  double vdRaw = j.kp * eD + j.intD - we * j.Lhat * j.iq;
  double vqRaw = j.kp * eQ + j.intQ + we * (j.Lhat * j.id + j.lambdahat);
  const double vMax = _bus.Vdc / std::sqrt(3.0);
  const double vMag = std::sqrt(vdRaw * vdRaw + vqRaw * vqRaw);
  if (vMag > vMax)
  {
    vdRaw *= vMax / vMag;
    vqRaw *= vMax / vMag;
    j.intD -= j.ki * eD * dt_;  // conditional-integration anti-windup
    j.intQ -= j.ki * eQ * dt_;
  }
  const double vdCmd = j.vdPrev;   // one-sample computation delay
  const double vqCmd = j.vqPrev;
  j.vdPrev = vdRaw;
  j.vqPrev = vqRaw;

  // Inverter: dead-time voltage error per phase, mapped to d-q.
  const double thE = j.p * j.thM;
  const double vDt = _bus.Vdc * (_bus.tDt / dt_);
  const double ia = j.id * std::cos(thE) - j.iq * std::sin(thE);
  const double ib = j.id * std::cos(thE - kTwoPiOver3) -
                    j.iq * std::sin(thE - kTwoPiOver3);
  const double ic = j.id * std::cos(thE + kTwoPiOver3) -
                    j.iq * std::sin(thE + kTwoPiOver3);
  const double ea = -vDt * std::tanh(ia / _bus.epsS);
  const double eb = -vDt * std::tanh(ib / _bus.epsS);
  const double ec = -vDt * std::tanh(ic / _bus.epsS);
  const double vd = vdCmd +
      2.0 / 3.0 * (ea * std::cos(thE) + eb * std::cos(thE - kTwoPiOver3) +
                    ec * std::cos(thE + kTwoPiOver3));
  const double vq = vqCmd -
      2.0 / 3.0 * (ea * std::sin(thE) + eb * std::sin(thE - kTwoPiOver3) +
                    ec * std::sin(thE + kTwoPiOver3));

  // Electrical + rotor ODE, one RK4 step.
  std::array<double, 5> x{j.id, j.iq, j.thM, j.wM, j.tauFsFilt};
  x = RK4Electrical(j, x, vd, vq, _thJ, _wJ, dt_);
  // Drive peak-current limit: the back-EMF of a free-spinning rotor far
  // exceeds the bus, and the model has no diode-regen path — the real
  // drive enforces its peak current instead of integrating i_q unbounded.
  j.id = std::clamp(x[0], -j.iMax, j.iMax);
  j.iq = std::clamp(x[1], -j.iMax, j.iMax);
  j.thM = x[2];
  j.wM = x[3];
  j.tauFsFilt = x[4];
  j.tauEm = 1.5 * j.p * j.lambda * j.iq;
  return 1.5 * (vd * j.id + vq * j.iq);  // electrical power drawn
}

std::array<double, 5> ActuatorDynamics::RK4Electrical(
    const JointActuator &j, const std::array<double, 5> &x,
    double _vd, double _vq, double _thJ, double _wJ, double _dt)
{
  auto deriv = [&](const std::array<double, 5> &s) {
    const double we = j.p * s[3];
    const double did = (_vd - j.R * s[0] + we * j.L * s[1]) / j.L;
    const double diq =
        (_vq - j.R * s[1] - we * j.L * s[0] - we * j.lambda) / j.L;
    const double phi = s[2] / j.N - _thJ;
    const double phiDot = s[3] / j.N - _wJ;
    // Maxwell flexspline: the spring force s[4] relaxes toward the
    // saturated raw spring with the time constant tauFsG (the gear's
    // structural bandwidth — it cannot transmit ~500 Hz spring-force
    // alternation; T6.3). The d*phiDot damping stays instantaneous, so
    // the element is passive and cannot destabilize the two-mass modes.
    const double tauSpringRaw = j.k0 * phi + j.k2 * phi * phi * phi;
    const double tauSpringSat =
        j.tauFsMax * std::tanh(tauSpringRaw / j.tauFsMax);
    const double tauFs = s[4] + j.d * phiDot;
    const double dTauFilt = (tauSpringSat - s[4]) / j.tauFsG;
    const double tauEm = 1.5 * j.p * j.lambda * s[1];
    // T6.3 4b — motor-side overspeed brake (the drive's speed limit,
    // enforced at the rotor where the real drive acts): linear damping
    // above wmMax, clamped. The rotor state is plugin-internal (no lag,
    // no relay instability).
    double tauBrakeM = 0.0;
    //if (std::abs(s[3]) > j.wmMax)
    //  tauBrakeM =
    //      std::clamp(-j.kvM * (s[3] - std::copysign(j.wmMax, s[3])),
    //                 -j.brakeMaxM, j.brakeMaxM);
    const double dwM = (tauEm - tauFs / j.N -
                        j.pCM * std::tanh(s[3] / j.eps) - j.pvM * s[3] -
                        tauBrakeM) /
                       j.Jm;
    return std::array<double, 5>{did, diq, s[3], dwM, dTauFilt};
  };
  const auto k1 = deriv(x);
  const auto k2 = deriv({x[0] + _dt / 2 * k1[0], x[1] + _dt / 2 * k1[1],
                         x[2] + _dt / 2 * k1[2], x[3] + _dt / 2 * k1[3],
                         x[4] + _dt / 2 * k1[4]});
  const auto k3 = deriv({x[0] + _dt / 2 * k2[0], x[1] + _dt / 2 * k2[1],
                         x[2] + _dt / 2 * k2[2], x[3] + _dt / 2 * k2[3],
                         x[4] + _dt / 2 * k2[4]});
  const auto k4 = deriv({x[0] + _dt * k3[0], x[1] + _dt * k3[1],
                         x[2] + _dt * k3[2], x[3] + _dt * k3[3],
                         x[4] + _dt * k3[4]});
  return {x[0] + _dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
          x[1] + _dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
          x[2] + _dt / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
          x[3] + _dt / 6 * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]),
          x[4] + _dt / 6 * (k1[4] + 2 * k2[4] + 2 * k3[4] + k4[4])};
}

std::array<double, 3> ActuatorDynamics::RK4Mechanical(
    const JointActuator &j, const std::array<double, 3> &x,
    double _tauEm, double _thJ, double _wJ, double _dt)
{
  auto deriv = [&](const std::array<double, 3> &s) {
    const double phi = s[0] / j.N - _thJ;
    const double phiDot = s[1] / j.N - _wJ;
    // Maxwell flexspline (see RK4Electrical).
    const double tauSpringRaw = j.k0 * phi + j.k2 * phi * phi * phi;
    const double tauSpringSat =
        j.tauFsMax * std::tanh(tauSpringRaw / j.tauFsMax);
    const double tauFs = s[2] + j.d * phiDot;
    const double dTauFilt = (tauSpringSat - s[2]) / j.tauFsG;
    // T6.3 4b — motor-side overspeed brake (see RK4Electrical).
    double tauBrakeM = 0.0;
    //if (std::abs(s[1]) > j.wmMax)
    //  tauBrakeM =
    //      std::clamp(-j.kvM * (s[1] - std::copysign(j.wmMax, s[1])),
    //                 -j.brakeMaxM, j.brakeMaxM);
    const double dwM = (_tauEm - tauFs / j.N -
                        j.pCM * std::tanh(s[1] / j.eps) - j.pvM * s[1] -
                        tauBrakeM) /
                       j.Jm;
    return std::array<double, 3>{s[1], dwM, dTauFilt};
  };
  const auto k1 = deriv(x);
  const auto k2 = deriv({x[0] + _dt / 2 * k1[0], x[1] + _dt / 2 * k1[1],
                         x[2] + _dt / 2 * k1[2]});
  const auto k3 = deriv({x[0] + _dt / 2 * k2[0], x[1] + _dt / 2 * k2[1],
                         x[2] + _dt / 2 * k2[2]});
  const auto k4 = deriv({x[0] + _dt * k3[0], x[1] + _dt * k3[1],
                         x[2] + _dt * k3[2]});
  return {x[0] + _dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
          x[1] + _dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
          x[2] + _dt / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])};
}
}  // namespace ur_plant_world

GZ_ADD_PLUGIN(
    ur_plant_world::ActuatorDynamics,
    gz::sim::System,
    ur_plant_world::ActuatorDynamics::ISystemConfigure,
    ur_plant_world::ActuatorDynamics::ISystemPreUpdate)
