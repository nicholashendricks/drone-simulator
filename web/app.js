import { DroneRenderer } from "./renderer.js";

const $ = (id) => document.getElementById(id);
const canvas = $("simulation");
const runtimeStatus = $("runtime-status");
const startupMessage = $("startup-message");
const keys = new Set();

let wasm;
let renderer;
let paused = false;
let lastFrame = 0;
let lastTelemetryUpdate = 0;
let gamepadToggleWasPressed = false;
const worldChanges = [];
const touchFlight = {
  leftX: 0,
  leftY: 0,
  rightX: 0,
  rightY: 0,
  leftActive: false,
  rightActive: false,
};

async function start() {
  registerServiceWorker();
  renderer = new DroneRenderer(canvas);
  const response = await fetch("./sim.wasm");
  if (!response.ok) {
    throw new Error("Simulation module not found. Run scripts/build-web.sh first.");
  }
  const { instance } = await WebAssembly.instantiateStreaming(response, {});
  wasm = instance.exports;
  if (typeof wasm.sim_reset !== "function" || typeof wasm.sim_tick !== "function") {
    throw new Error("The WebAssembly module is missing required simulation exports.");
  }

  bindControls();
  try {
    await renderer.initialize();
    await Promise.all([
      renderer.loadGltf("./assets/hill-course.gltf", "world"),
      renderer.loadGltf("./assets/wind-tunnel.gltf", "wind-tunnel"),
      renderer.loadGltf("./assets/quadcopter.gltf", "drone"),
    ]);
    renderer.setScenario($("level-select").value);
    startupMessage.classList.add("hidden");
    runtimeStatus.textContent = "WEBGPU · GLTF ASSETS READY";
  } catch (error) {
    console.error("3D renderer could not start:", error);
    startupMessage.textContent = `${error.message} Controls and simulation remain available.`;
    runtimeStatus.textContent = "SIMULATION READY · RENDERER UNAVAILABLE";
  }
  requestAnimationFrame(frame);
}

function registerServiceWorker() {
  if (!("serviceWorker" in navigator)) return;
  const alreadyControlled = Boolean(navigator.serviceWorker.controller);
  navigator.serviceWorker.register("./sw.js", { updateViaCache: "none" })
    .then((registration) => {
      registration.update().catch((error) => {
        console.warn("Could not check for app updates:", error);
      });
    })
    .catch((error) => {
      console.error("Offline support could not be registered:", error);
      runtimeStatus.textContent = "OFFLINE CACHE UNAVAILABLE";
    });
  navigator.serviceWorker.addEventListener("controllerchange", () => {
    if (alreadyControlled) window.location.reload();
  });
}

function bindControls() {
  $("level-select").addEventListener("change", selectLevel);
  $("pause-button").addEventListener("click", togglePause);
  $("autonomy-button").addEventListener("click", toggleAutonomy);
  $("reset-button").addEventListener("click", resetSimulation);
  $("camera-zoom-in").addEventListener("click", () => renderer.zoomBy(0.8));
  $("camera-zoom-out").addEventListener("click", () => renderer.zoomBy(1.25));
  $("camera-reset-view").addEventListener("click", () => renderer.resetCamera());
  $("save-button").addEventListener("click", saveRun);
  $("wind-speed").addEventListener("input", applyWind);
  $("wind-direction").addEventListener("input", applyWind);
  $("wind-speed").addEventListener("change", recordWindChange);
  $("wind-direction").addEventListener("change", recordWindChange);
  for (const id of ["weather-rain", "weather-fog", "weather-snow"]) {
    $(id).addEventListener("change", () => {
      applyWeather();
      recordWeatherChange();
    });
  }
  $("directional-light-enabled").addEventListener("change", () => {
    applyDirectionalLight();
    recordDirectionalLightChange();
  });
  for (const id of [
    "directional-light-azimuth",
    "directional-light-elevation",
    "directional-light-intensity",
    "directional-light-temperature",
  ]) {
    $(id).addEventListener("input", applyDirectionalLight);
    $(id).addEventListener("change", recordDirectionalLightChange);
  }
  $("drone-spotlight-enabled").addEventListener("change", () => {
    applyDroneSpotlight();
    recordDroneSpotlightChange();
  });
  for (const id of ["drone-spotlight-intensity", "drone-spotlight-angle"]) {
    $(id).addEventListener("input", applyDroneSpotlight);
    $(id).addEventListener("change", recordDroneSpotlightChange);
  }
  $("show-airflow").addEventListener("change", applyVisualizations);
  $("show-rotor-wake").addEventListener("change", applyVisualizations);
  $("flow-visualization").addEventListener("change", () => {
    applyVisualizations();
    updateFlowVisualizationNote();
  });
  $("fly-mode-button").addEventListener("click", toggleAutonomy);
  $("world-settings-button").addEventListener("click", () => {
    $("world-card").scrollIntoView({ behavior: "smooth", block: "center" });
  });
  bindVirtualStick("left", "left-stick-base", "left-stick-knob");
  bindVirtualStick("right", "right-stick-base", "right-stick-knob");
  wasm.sim_set_scenario(0);
  applyWind();
  applyWeather();
  applyDirectionalLight();
  applyDroneSpotlight();
  applyVisualizations();
  syncFlightMode();
  updateMissionDisplay();

  window.addEventListener("keydown", (event) => {
    keys.add(event.code);
    if (event.repeat) return;
    if (event.code === "KeyG") toggleAutonomy();
    if (event.code === "Space") {
      event.preventDefault();
      togglePause();
    }
    if (event.code === "KeyR" && event.shiftKey) resetSimulation();
  });
  window.addEventListener("keyup", (event) => keys.delete(event.code));
}

function selectLevel() {
  if (!wasm) return;
  const tunnel = $("level-select").value === "wind-tunnel";
  wasm.sim_set_scenario(tunnel ? 1 : 0);
  if (renderer) renderer.setScenario($("level-select").value);
  $("wind-speed").value = tunnel ? "6" : "0";
  $("wind-direction").value = tunnel ? "180" : "0";
  $("flow-visualization").value = "0";
  $("show-airflow").checked = true;
  $("show-rotor-wake").checked = true;
  paused = false;
  worldChanges.length = 0;
  resetTouchSticks();
  $("pause-button").textContent = "Pause";
  $("save-status").textContent = "";
  applyWind();
  applyVisualizations();
  syncFlightMode();
  updateMissionDisplay();
  updateTelemetry();
}

function updateMissionDisplay() {
  const tunnel = $("level-select").value === "wind-tunnel";
  $("mission-title").textContent = tunnel ? "Wind tunnel" : "Hill course";
  $("mission-objective").textContent = tunnel
    ? "Hold station in the airflow"
    : "Navigate the waypoint course";
  $("mission-detail").textContent = tunnel
    ? "The drone stays fixed as live air particles curve around its frame and rotor wash."
    : "Loop through all six markers while avoiding the terrain and columns.";
  $("waypoint-progress").textContent = tunnel ? "HOLD" : "0 / 6";
  $("target-coordinates").classList.toggle("hidden", tunnel);
  $("flow-visualization-controls").classList.toggle("hidden", !tunnel);
  $("autonomy-button").disabled = tunnel;
  $("autonomy-button").textContent = tunnel ? "Stationary hold" : "Autonomy: On";
  $("world-note").textContent = tunnel
    ? "Choose particle traces, pressure estimate, or local velocity vectors. Rotor intake and downwash share one airflow field."
    : "Wind affects flight. Weather and light are visual controls. Azimuth 0° points along +X; elevation is above the horizon.";
  updateFlowVisualizationNote();
}

function updateFlowVisualizationNote() {
  const descriptions = {
    "0": "Particle paths show rotor intake and downwash.",
    "1": "Pressure coefficient sampled throughout a 7×7×7 volume; warm is high, blue is low.",
    "2": "Velocity vectors sampled throughout the same 3D volume.",
  };
  $("flow-visualization-note").textContent =
    descriptions[$("flow-visualization").value] ?? descriptions["0"];
}

function recordWorldChange(type, values) {
  if (!wasm) return;
  worldChanges.push({
    timeSeconds: wasm.sim_elapsed_seconds(),
    type,
    values,
  });
}

function recordWindChange() {
  recordWorldChange("wind", {
    speedMetersPerSecond: Number($("wind-speed").value),
    directionDegrees: Number($("wind-direction").value),
  });
}

function recordWeatherChange() {
  recordWorldChange("weather", {
    rain: $("weather-rain").checked,
    fog: $("weather-fog").checked,
    snow: $("weather-snow").checked,
  });
}

function directionalLightSettings() {
  return {
    enabled: $("directional-light-enabled").checked,
    azimuthDegrees: Number($("directional-light-azimuth").value),
    elevationDegrees: Number($("directional-light-elevation").value),
    intensity: Number($("directional-light-intensity").value),
    colorTemperatureKelvin: Number($("directional-light-temperature").value),
  };
}

function applyDirectionalLight() {
  const settings = directionalLightSettings();
  renderer.setDirectionalLight({
    enabled: settings.enabled,
    azimuth: settings.azimuthDegrees,
    elevation: settings.elevationDegrees,
    intensity: settings.intensity,
    temperature: settings.colorTemperatureKelvin,
  });
  $("directional-light-azimuth-value").textContent = `${settings.azimuthDegrees}°`;
  $("directional-light-elevation-value").textContent = `${settings.elevationDegrees}°`;
  $("directional-light-intensity-value").textContent = `${settings.intensity.toFixed(2)}×`;
  $("directional-light-temperature-value").textContent = `${settings.colorTemperatureKelvin} K`;
}

function recordDirectionalLightChange() {
  recordWorldChange("directional-light", directionalLightSettings());
}

function droneSpotlightSettings() {
  return {
    enabled: $("drone-spotlight-enabled").checked,
    intensity: Number($("drone-spotlight-intensity").value),
    beamAngleDegrees: Number($("drone-spotlight-angle").value),
  };
}

function applyDroneSpotlight() {
  const settings = droneSpotlightSettings();
  renderer.setDroneSpotlight({
    enabled: settings.enabled,
    intensity: settings.intensity,
    beamAngle: settings.beamAngleDegrees,
  });
  $("drone-spotlight-intensity-value").textContent = `${settings.intensity.toFixed(1)}×`;
  $("drone-spotlight-angle-value").textContent = `${settings.beamAngleDegrees}°`;
}

function recordDroneSpotlightChange() {
  recordWorldChange("drone-spotlight", droneSpotlightSettings());
}

function applyWind() {
  if (!wasm) return;
  const speed = Number($("wind-speed").value);
  const direction = Number($("wind-direction").value);
  wasm.sim_set_wind(speed, direction);
  $("wind-speed-value").textContent = `${speed.toFixed(1)} m/s`;
  $("wind-direction-value").textContent = `${direction}°`;
  updateEnvironmentChip();
}

function applyWeather() {
  if (!wasm) return;
  const rain = $("weather-rain").checked;
  const fog = $("weather-fog").checked;
  const snow = $("weather-snow").checked;
  wasm.sim_set_weather(Number(rain), Number(fog), Number(snow));
  $("fog-effect").classList.toggle("hidden", !fog);
  updateEnvironmentChip();
}

function updateEnvironmentChip() {
  const speed = Number($("wind-speed").value);
  const direction = Number($("wind-direction").value);
  const types = [
    $("weather-rain").checked && "RAIN",
    $("weather-fog").checked && "FOG",
    $("weather-snow").checked && "SNOW",
  ].filter(Boolean);
  const conditions = speed > 0
    ? [`WIND ${speed.toFixed(1)} M/S · ${String(direction).padStart(3, "0")}°`]
    : [];
  conditions.push(...types);
  $("environment-chip").textContent = conditions.length > 0
    ? conditions.join(" · ")
    : "EARTH · CALM AIR";
}

function applyVisualizations() {
  if (!wasm) return;
  wasm.sim_set_visualizations(
    Number($("show-airflow").checked),
    Number($("show-rotor-wake").checked),
  );
  wasm.sim_set_flow_visualization(Number($("flow-visualization").value));
}

function togglePause() {
  paused = !paused;
  wasm?.sim_set_paused(Number(paused));
  $("pause-button").textContent = paused ? "Resume" : "Pause";
  runtimeStatus.textContent = paused ? "PAUSED" : "WEBGPU · WASM READY";
}

function toggleAutonomy() {
  if (!wasm || $("level-select").value === "wind-tunnel") return;
  const enabled = wasm.sim_autonomy_enabled() === 0;
  wasm.sim_set_autonomy_enabled(Number(enabled));
  syncFlightMode();
  updateFlightHint(enabled);
}

function syncFlightMode() {
  if (!wasm) return;
  const autonomous = wasm.sim_autonomy_enabled() !== 0;
  const tunnel = $("level-select").value === "wind-tunnel";
  if (tunnel) {
    $("autonomy-button").disabled = true;
    $("autonomy-button").textContent = "Stationary hold";
    $("fly-mode-button").classList.add("hidden");
    $("mode-chip").textContent = "WIND TUNNEL · FIXED HOVER";
    $("mobile-sticks").classList.remove("active");
    renderer.setFirstPerson(false);
    $("input-hint").textContent = "The drone holds position while tunnel airflow and rotor wash are visualized.";
    resetTouchSticks();
    return;
  }
  $("autonomy-button").disabled = false;
  $("fly-mode-button").classList.remove("hidden");
  $("autonomy-button").textContent = `Autonomy: ${autonomous ? "On" : "Off"}`;
  $("fly-mode-button").textContent = autonomous ? "Take control" : "Return to autopilot";
  $("mode-chip").textContent = autonomous ? "AUTONOMOUS" : "ONBOARD CAMERA · MANUAL";
  $("mobile-sticks").classList.toggle("active", !autonomous);
  renderer.setFirstPerson(!autonomous);
  updateFlightHint(autonomous);
  if (autonomous) resetTouchSticks();
}

function updateFlightHint(autonomous) {
  const phoneLayout = window.matchMedia("(max-width: 680px), (pointer: coarse)").matches;
  $("input-hint").textContent = autonomous
    ? (phoneLayout
      ? "Tap Take control to fly manually. Manual flight switches to the onboard camera."
      : "Autopilot enabled. Press G to take control.")
    : (phoneLayout
      ? "Left stick: forward/back and lateral. Right stick: altitude and drone yaw."
      : "Gamepad: left stick roll/pitch · right stick yaw · triggers throttle. Keyboard: WASD, Q/E, R/F.");
}

function bindVirtualStick(side, baseId, knobId) {
  const base = $(baseId);
  const knob = $(knobId);
  let pointerId = null;
  let centerX = 0;
  let centerY = 0;
  let radius = 1;

  function update(event) {
    const dx = event.clientX - centerX;
    const dy = event.clientY - centerY;
    const distance = Math.hypot(dx, dy);
    const limited = distance > radius ? radius / distance : 1;
    const x = (dx * limited) / radius;
    const y = (dy * limited) / radius;
    knob.style.transform = `translate(${x * 29}px, ${y * 29}px)`;
    if (side === "left") {
      touchFlight.leftX = x;
      touchFlight.leftY = y;
    } else {
      touchFlight.rightX = x;
      touchFlight.rightY = y;
    }
  }

  base.addEventListener("pointerdown", (event) => {
    if (wasm?.sim_autonomy_enabled() !== 0) return;
    event.preventDefault();
    event.stopPropagation();
    const bounds = base.getBoundingClientRect();
    centerX = bounds.left + bounds.width / 2;
    centerY = bounds.top + bounds.height / 2;
    radius = Math.max(1, bounds.width / 2 - 20);
    pointerId = event.pointerId;
    base.setPointerCapture(pointerId);
    touchFlight[`${side}Active`] = true;
    update(event);
  });
  base.addEventListener("pointermove", (event) => {
    if (event.pointerId !== pointerId) return;
    event.preventDefault();
    event.stopPropagation();
    update(event);
  });
  const release = (event) => {
    if (event.pointerId !== pointerId) return;
    event.preventDefault();
    event.stopPropagation();
    pointerId = null;
    touchFlight[`${side}Active`] = false;
    if (side === "left") {
      touchFlight.leftX = 0;
      touchFlight.leftY = 0;
    } else {
      touchFlight.rightX = 0;
      touchFlight.rightY = 0;
    }
    knob.style.transform = "translate(0, 0)";
  };
  base.addEventListener("pointerup", release);
  base.addEventListener("pointercancel", release);
}

function resetTouchSticks() {
  touchFlight.leftX = 0;
  touchFlight.leftY = 0;
  touchFlight.rightX = 0;
  touchFlight.rightY = 0;
  touchFlight.leftActive = false;
  touchFlight.rightActive = false;
  $("left-stick-knob").style.transform = "translate(0, 0)";
  $("right-stick-knob").style.transform = "translate(0, 0)";
}

function resetSimulation() {
  wasm?.sim_reset();
  paused = false;
  worldChanges.length = 0;
  resetTouchSticks();
  $("pause-button").textContent = "Pause";
  $("objective-status").textContent = "In progress";
  $("objective-dot").classList.remove("complete");
  $("save-status").textContent = "";
  runtimeStatus.textContent = renderer?.device
    ? "WEBGPU · GLTF ASSETS READY"
    : "SIMULATION READY · RENDERER UNAVAILABLE";
  applyWind();
  applyWeather();
  applyDirectionalLight();
  applyDroneSpotlight();
  applyVisualizations();
  syncFlightMode();
}

function updateManualControls() {
  const gamepad = [...(navigator.getGamepads?.() ?? [])].find((item) => item !== null);
  const gamepadTogglePressed = gamepad?.buttons[0]?.pressed ?? false;
  if (gamepadTogglePressed && !gamepadToggleWasPressed) toggleAutonomy();
  gamepadToggleWasPressed = gamepadTogglePressed;
  if (wasm.sim_autonomy_enabled() !== 0) return;

  let roll = axisFromKeys("KeyD", "KeyA");
  let pitch = axisFromKeys("KeyW", "KeyS");
  let yaw = axisFromKeys("KeyE", "KeyQ");
  let throttle = 0.55 + axisFromKeys("KeyR", "KeyF") * 0.45;
  if (touchFlight.leftActive || touchFlight.rightActive) {
    roll = touchFlight.leftX;
    pitch = -touchFlight.leftY;
    yaw = touchFlight.rightX;
    throttle = Math.max(0, Math.min(1, 0.5 - touchFlight.rightY * 0.5));
  } else if (gamepad) {
    roll = deadzone(gamepad.axes[0] ?? 0);
    pitch = -deadzone(gamepad.axes[1] ?? 0);
    yaw = deadzone(gamepad.axes[2] ?? 0);
    const low = gamepad.buttons[6]?.value ?? 0;
    const high = gamepad.buttons[7]?.value ?? 0;
    throttle = Math.max(0, Math.min(1, 0.5 + (high - low) * 0.5));
    $("input-hint").textContent = "Gamepad connected · left stick roll/pitch · right stick yaw · triggers throttle.";
  }
  wasm.sim_set_controls(roll, pitch, yaw, throttle);
}

function axisFromKeys(positive, negative) {
  return Number(keys.has(positive)) - Number(keys.has(negative));
}

function deadzone(value) {
  return Math.abs(value) < 0.12 ? 0 : Math.sign(value) * (Math.abs(value) - 0.12) / 0.88;
}

function frame(now) {
  const elapsed = lastFrame === 0 ? 0 : Math.min((now - lastFrame) / 1000, 0.1);
  lastFrame = now;
  updateManualControls();
  wasm.sim_tick(elapsed);

  const vertexCount = wasm.sim_render_vertices();
  try {
    renderer.render(
      wasm.memory,
      wasm.sim_render_buffer_ptr(),
      vertexCount,
      {
        position: [wasm.sim_position_x(), wasm.sim_position_y(), wasm.sim_position_z()],
        attitude: [wasm.sim_attitude_x(), wasm.sim_attitude_y(), wasm.sim_attitude_z()],
      },
    );
  } catch (error) {
    console.error("3D rendering failed:", error);
    runtimeStatus.textContent = "SIMULATION RUNNING · RENDERING FAILED";
    renderer.device = null;
  }

  if (now - lastTelemetryUpdate >= 100) {
    updateTelemetry();
    lastTelemetryUpdate = now;
  }
  requestAnimationFrame(frame);
}

function updateTelemetry() {
  const x = wasm.sim_position_x();
  const y = wasm.sim_position_y();
  const z = wasm.sim_position_z();
  const speed = wasm.sim_velocity();
  const battery = wasm.sim_battery_wh();
  const seconds = wasm.sim_elapsed_seconds();
  $("altitude").innerHTML = `${z.toFixed(2)} <small>m</small>`;
  $("airspeed").innerHTML = `${speed.toFixed(2)} <small>m/s</small>`;
  $("battery").innerHTML = `${battery.toFixed(1)} <small>Wh</small>`;
  $("flight-time").textContent = `${Math.floor(seconds / 60)}:${String(Math.floor(seconds % 60)).padStart(2, "0")}`;
  $("position-readout").textContent = `Position ${x.toFixed(2)}, ${y.toFixed(2)}, ${z.toFixed(2)} m`;
  const waypointIndex = wasm.sim_waypoint_index();
  const waypointCount = wasm.sim_waypoint_count();
  const lapsCompleted = wasm.sim_waypoint_lap_count();
  if ($("level-select").value === "wind-tunnel") {
    $("waypoint-progress").textContent = `${Number($("wind-speed").value).toFixed(1)} m/s`;
    $("objective-status").textContent = "Stationary in test airflow";
    $("objective-dot").classList.add("complete");
    for (let index = 0; index < 4; index += 1) {
      $(`rpm-${index}`).textContent = Math.round(wasm.sim_motor_rpm(index)).toLocaleString();
    }
    return;
  }
  $("waypoint-progress").textContent = `${waypointIndex} / ${waypointCount}`;
  $("target-x").textContent = `${wasm.sim_waypoint_x().toFixed(1)} m`;
  $("target-y").textContent = `${wasm.sim_waypoint_y().toFixed(1)} m`;
  $("target-z").textContent = `${wasm.sim_waypoint_z().toFixed(1)} m`;
  for (let index = 0; index < 4; index += 1) {
    $(`rpm-${index}`).textContent = Math.round(wasm.sim_motor_rpm(index)).toLocaleString();
  }
  if (lapsCompleted > 0) {
    $("objective-status").textContent = `Lap ${lapsCompleted + 1} · Waypoint ${waypointIndex + 1}`;
    $("objective-dot").classList.add("complete");
  } else {
    $("objective-status").textContent = `Waypoint ${waypointIndex + 1} in progress`;
    $("objective-dot").classList.remove("complete");
  }
}

function saveRun() {
  const result = {
    savedAt: new Date().toISOString(),
    scenario: $("level-select").value,
    waypointCount: wasm.sim_waypoint_count(),
    waypointIndex: wasm.sim_waypoint_index(),
    waypointsCompleted: wasm.sim_waypoints_completed(),
    lapsCompleted: wasm.sim_waypoint_lap_count(),
    elapsedSeconds: wasm.sim_elapsed_seconds(),
    position: [wasm.sim_position_x(), wasm.sim_position_y(), wasm.sim_position_z()],
    batteryWh: wasm.sim_battery_wh(),
    wind: {
      speedMetersPerSecond: Number($("wind-speed").value),
      directionDegrees: Number($("wind-direction").value),
    },
    weather: {
      rain: $("weather-rain").checked,
      fog: $("weather-fog").checked,
      snow: $("weather-snow").checked,
    },
    directionalLight: directionalLightSettings(),
    droneSpotlight: droneSpotlightSettings(),
    worldChanges: [...worldChanges],
  };
  try {
    const runs = JSON.parse(localStorage.getItem("drone-simulator-runs") ?? "[]");
    if (!Array.isArray(runs)) throw new Error("Stored run history is invalid.");
    runs.push(result);
    localStorage.setItem("drone-simulator-runs", JSON.stringify(runs.slice(-50)));
    $("save-status").textContent = `Run saved locally · ${runs.length} recorded`;
  } catch (error) {
    console.error("Run could not be saved:", error);
    $("save-status").textContent = `Save failed: ${error.message}`;
    $("save-status").style.color = "#ff8c86";
  }
}

start().catch((error) => {
  console.error("Simulation could not start:", error);
  startupMessage.textContent = error.message;
  runtimeStatus.textContent = "STARTUP FAILED";
});
