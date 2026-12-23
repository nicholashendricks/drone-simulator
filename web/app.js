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

async function start() {
  registerServiceWorker();
  renderer = new DroneRenderer(canvas);
  await renderer.initialize();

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
  startupMessage.classList.add("hidden");
  runtimeStatus.textContent = "WEBGPU · WASM READY";
  requestAnimationFrame(frame);
}

function registerServiceWorker() {
  if (!("serviceWorker" in navigator)) return;
  navigator.serviceWorker.register("./sw.js").catch((error) => {
    console.error("Offline support could not be registered:", error);
    runtimeStatus.textContent = "OFFLINE CACHE UNAVAILABLE";
  });
}

function bindControls() {
  $("pause-button").addEventListener("click", togglePause);
  $("autonomy-button").addEventListener("click", toggleAutonomy);
  $("reset-button").addEventListener("click", resetSimulation);
  $("save-button").addEventListener("click", saveRun);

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

function togglePause() {
  paused = !paused;
  wasm?.sim_set_paused(Number(paused));
  $("pause-button").textContent = paused ? "Resume" : "Pause";
  runtimeStatus.textContent = paused ? "PAUSED" : "WEBGPU · WASM READY";
}

function toggleAutonomy() {
  if (!wasm) return;
  const enabled = wasm.sim_autonomy_enabled() === 0;
  wasm.sim_set_autonomy_enabled(Number(enabled));
  $("autonomy-button").textContent = `Autonomy: ${enabled ? "On" : "Off"}`;
  $("mode-chip").textContent = enabled ? "AUTONOMOUS" : "MANUAL";
  $("input-hint").textContent = enabled
    ? "Autopilot enabled. Press G to switch to manual flight."
    : "Gamepad: left stick roll/pitch · right stick yaw · triggers throttle. Keyboard: WASD, Q/E, R/F.";
}

function resetSimulation() {
  wasm?.sim_reset();
  paused = false;
  $("pause-button").textContent = "Pause";
  $("autonomy-button").textContent = "Autonomy: On";
  $("mode-chip").textContent = "AUTONOMOUS";
  $("objective-status").textContent = "In progress";
  $("objective-dot").classList.remove("complete");
  $("save-status").textContent = "";
  runtimeStatus.textContent = "WEBGPU · WASM READY";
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
  if (gamepad) {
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
  renderer.render(
    wasm.memory,
    wasm.sim_render_buffer_ptr(),
    vertexCount,
  );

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
  for (let index = 0; index < 4; index += 1) {
    $(`rpm-${index}`).textContent = Math.round(wasm.sim_motor_rpm(index)).toLocaleString();
  }
  if (wasm.sim_waypoint_reached() !== 0) {
    $("objective-status").textContent = "Waypoint reached";
    $("objective-dot").classList.add("complete");
  }
}

function saveRun() {
  const result = {
    savedAt: new Date().toISOString(),
    waypointReached: wasm.sim_waypoint_reached() !== 0,
    elapsedSeconds: wasm.sim_elapsed_seconds(),
    position: [wasm.sim_position_x(), wasm.sim_position_y(), wasm.sim_position_z()],
    batteryWh: wasm.sim_battery_wh(),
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
