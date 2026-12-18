"use strict";

const byId = (id) => document.getElementById(id);
const encoder = new TextEncoder();
const decoder = new TextDecoder();

let port = null;
let reader = null;
let writer = null;
let commandQueue = Promise.resolve();
let connected = false;
let running = false;
let runPending = false;
let zTestActive = false;
let targetDirty = false;
let settingsLoaded = false;
let receiveBuffer = "";

function setStatus(message) {
  byId("status").textContent = message;
}

function setConnection(message, isConnected) {
  const element = byId("connection");
  element.textContent = message;
  element.classList.toggle("connected", isConnected);
  byId("connectButton").textContent = isConnected ? "Disconnect" : "Connect USB";

  for (const id of [
    "targetCount", "leftPwm", "rightPwm", "blackThreshold", "blackIsHigh"
  ]) {
    byId(id).disabled = !isConnected || !settingsLoaded || running || runPending;
  }
  byId("applyButton").disabled =
    !isConnected || !settingsLoaded || running || runPending;
  byId("runButton").disabled =
    !isConnected || !settingsLoaded || running || runPending || zTestActive;
  byId("stopButton").disabled = !isConnected || (!running && !runPending);
  byId("resetButton").disabled = !isConnected || running || runPending;
  byId("zTestButton").disabled = !isConnected || running || runPending;
  byId("turnLeftButton").disabled = !isConnected || running || runPending;
  byId("turnRightButton").disabled = !isConnected || running || runPending;
  byId("zTestButton").textContent = zTestActive
    ? "Stop Z-axis test" : "Start Z-axis test";
}

function sendCommand(command) {
  if (!writer) return Promise.reject(new Error("Connect to the Arduino first."));
  const activeWriter = writer;
  const write = commandQueue.then(() =>
    activeWriter.write(encoder.encode(`${command}\n`))
  );
  commandQueue = write.catch((error) => {
    setStatus(`Serial write failed: ${error.message}`);
  });
  return write;
}

function handleLine(line) {
  if (line.startsWith("@T,")) {
    const fields = line.split(",");
    if (fields.length < 15) return;
    byId("count").textContent = fields[1];
    if (!targetDirty) byId("targetDisplay").textContent = fields[2];
    if (!settingsLoaded) {
      byId("targetCount").value = fields[2];
      byId("leftPwm").value = fields[9];
      byId("rightPwm").value = fields[10];
      byId("blackThreshold").value = fields[11];
      byId("blackIsHigh").value = fields[12];
      settingsLoaded = true;
    }
    running = fields[3] === "1";
    const turning = fields[13] === "1";
    zTestActive = fields[14] === "1";
    byId("sensor").textContent = fields[4] === "1" ? "DETECTED" : "CLEAR";
    byId("runState").textContent = turning ? "TURNING" : running ? "RUNNING" : "STOPPED";
    byId("leftOutput").textContent = fields[5];
    byId("rightOutput").textContent = fields[6];
    byId("lineError").textContent = fields[7];
    byId("lineMask").textContent = fields[8];
    setConnection("Connected · 115200 baud", true);
  } else if (line.startsWith("@G,")) {
    const fields = line.split(",");
    if (fields.length < 7) return;
    const has6050 = fields[1] === "1";
    const has6500 = fields[2] === "1";
    byId("imuStatus").textContent = has6050 && has6500
      ? "Both IMUs ready"
      : has6050 ? "MPU6050 only" : has6500 ? "MPU6500 only" : "No IMU";
    byId("gyro6050").textContent = has6050 ? `${fields[3]} °/s` : "--";
    byId("gyro6500").textContent = has6500 ? `${fields[4]} °/s` : "--";
    byId("gyroAverage").textContent = has6050 || has6500
      ? `${fields[5]} °/s` : "--";
    byId("yawAngle").textContent = has6050 || has6500
      ? `${fields[6]}°` : "--";
  } else if (line.startsWith("@S,")) {
    const fields = line.split(",");
    if (fields.length < 11) return;
    const threshold = Number(fields[1]);
    const blackIsHigh = fields[2] === "1";
    for (let i = 0; i < 8; i++) {
      const reading = Number(fields[i + 3]);
      const onBlack = blackIsHigh ? reading >= threshold : reading <= threshold;
      byId(`sensorValue${i}`).textContent = fields[i + 3];
      byId(`sensorCell${i}`).classList.toggle("active", onBlack);
    }
  } else if (line.startsWith("@ACK,")) {
    const status = line.slice(5);
    if (status === "TARGET_REACHED") setStatus("Target junction count reached; motors stopped.");
    else if (status === "RUN") setStatus("Run started. The counter resets for each run.");
    else if (status === "CONFIG_SAVED") {
      targetDirty = false;
      byId("targetDisplay").textContent = byId("targetCount").value;
      setStatus("Settings saved to EEPROM.");
    }
    else if (status === "STOP") setStatus("Robot stopped.");
    else if (status === "RESET") setStatus("Junction count reset.");
    else if (status === "ZTEST_ON") setStatus("Z-axis test active. Rotate the robot by hand to check gyro response.");
    else if (status === "ZTEST_OFF") setStatus("Z-axis test stopped.");
    else if (status.startsWith("TURN_STARTED,")) {
      setStatus(`Starting ${status.endsWith("LEFT") ? "left" : "right"} 90° turn.`);
    }
    else if (status === "TURN_COMPLETE") setStatus("90° turn complete.");
  } else if (line.startsWith("@ERR,")) {
    const error = line.slice(5);
    const messages = {
      IMU_UNAVAILABLE: "No calibrated IMU is available; check the Z-axis wiring and sensor.",
      IMU_READ_FAILED: "IMU read failed; motors stopped.",
      TURN_TIMEOUT: "Turn timed out; motors stopped. Check gyro direction and turn calibration.",
      STOP_ZTEST_BEFORE_RUN: "Stop the Z-axis test before starting line-follow mode.",
      STOP_BEFORE_TURN: "Stop the current run before starting a turn.",
      STOP_BEFORE_ZTEST: "Stop the current run before starting the Z-axis test."
    };
    setStatus(messages[error] || `Error: ${error}`);
    if (error === "HEARTBEAT_TIMEOUT") {
      running = false;
      zTestActive = false;
      setConnection("Connected · 115200 baud", true);
    }
    if (error === "TURN_TIMEOUT" || error === "IMU_READ_FAILED") {
      running = false;
    }
  }
}

async function readSerial(activeReader) {
  try {
    while (connected && activeReader === reader) {
      const { value, done } = await activeReader.read();
      if (done) break;
      receiveBuffer += decoder.decode(value, { stream: true });
      let newline = receiveBuffer.indexOf("\n");
      while (newline !== -1) {
        const line = receiveBuffer.slice(0, newline).trim();
        receiveBuffer = receiveBuffer.slice(newline + 1);
        if (line) handleLine(line);
        newline = receiveBuffer.indexOf("\n");
      }
    }
  } catch (error) {
    if (connected) setStatus(`Serial read failed: ${error.message}`);
  }
}

async function connect() {
  if (!("serial" in navigator)) {
    setStatus("Web Serial needs Chrome or Edge on localhost.");
    return;
  }

  try {
    port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200 });
    reader = port.readable.getReader();
    writer = port.writable.getWriter();
    connected = true;
    running = false;
    zTestActive = false;
    receiveBuffer = "";
    targetDirty = false;
    settingsLoaded = false;
    setConnection("Connected · 115200 baud", true);
    setStatus("USB connected. Loading saved settings...");
    readSerial(reader);
  } catch (error) {
    setStatus(`Connection failed: ${error.message}`);
    await disconnect();
  }
}

async function disconnect() {
  if (writer && (running || runPending || zTestActive)) {
    try {
      await sendCommand("STOP");
    } catch (error) {
      console.warn("Could not send STOP before closing the port.", error);
    }
  }

  connected = false;
  running = false;
  zTestActive = false;
  const activeReader = reader;
  const activeWriter = writer;
  reader = null;
  writer = null;

  try {
    await commandQueue;
  } catch (error) {
    console.warn("Pending serial write failed during disconnect.", error);
  }
  if (activeReader) {
    try {
      await activeReader.cancel();
    } catch (error) {
      console.warn("Serial reader cancellation failed.", error);
    }
    activeReader.releaseLock();
  }
  if (activeWriter) activeWriter.releaseLock();
  if (port) {
    try {
      await port.close();
    } catch (error) {
      setStatus(`Port close failed: ${error.message}`);
    }
  }
  port = null;
  setConnection("Disconnected", false);
}

function getConfiguration() {
  const target = Number(byId("targetCount").value);
  const leftPwm = Number(byId("leftPwm").value);
  const rightPwm = Number(byId("rightPwm").value);
  const threshold = Number(byId("blackThreshold").value);
  const blackIsHigh = byId("blackIsHigh").value;
  if (!Number.isInteger(target) || target < 1 || target > 255 ||
      !Number.isInteger(leftPwm) || leftPwm < 0 || leftPwm > 255 ||
      !Number.isInteger(rightPwm) || rightPwm < 0 || rightPwm > 255 ||
      !Number.isInteger(threshold) || threshold < 0 || threshold > 1023) {
    throw new Error("Check the junction target, motor PWM values, and sensor threshold.");
  }
  return `CONFIG,${target},${leftPwm},${rightPwm},${threshold},${blackIsHigh}`;
}

async function applySettings() {
  try {
    await sendCommand(getConfiguration());
  } catch (error) {
    setStatus(error.message);
  }
}

async function startRun() {
  if (runPending || running || zTestActive) return;
  runPending = true;
  setConnection("Connected · 115200 baud", connected);
  try {
    await sendCommand(getConfiguration());
    await sendCommand("RUN");
  } catch (error) {
    setStatus(error.message);
  } finally {
    runPending = false;
    setConnection("Connected · 115200 baud", connected);
  }
}

async function startTurn(direction) {
  if (runPending || running) return;
  runPending = true;
  setConnection("Connected · 115200 baud", connected);
  try {
    await sendCommand(`TURN,${direction}`);
  } catch (error) {
    setStatus(error.message);
  } finally {
    runPending = false;
    setConnection("Connected · 115200 baud", connected);
  }
}

function toggleZTest() {
  if (connected && !running && !runPending) {
    sendCommand("ZTEST").catch((error) => setStatus(error.message));
  }
}

function stopRun() {
  if (connected && (running || runPending)) {
    sendCommand("STOP").catch((error) => setStatus(error.message));
  }
}

byId("connectButton").addEventListener("click", () => {
  if (connected) disconnect();
  else connect();
});
byId("targetCount").addEventListener("input", () => {
  targetDirty = true;
  byId("targetDisplay").textContent = byId("targetCount").value || "--";
});
byId("applyButton").addEventListener("click", applySettings);
byId("runButton").addEventListener("click", startRun);
byId("stopButton").addEventListener("click", stopRun);
byId("zTestButton").addEventListener("click", toggleZTest);
byId("turnLeftButton").addEventListener("click", () => startTurn("LEFT"));
byId("turnRightButton").addEventListener("click", () => startTurn("RIGHT"));
byId("resetButton").addEventListener("click", () => {
  sendCommand("RESET").catch((error) => setStatus(error.message));
});

window.addEventListener("keydown", (event) => {
  if (event.code === "Space" && !(event.target instanceof HTMLInputElement)) {
    event.preventDefault();
    stopRun();
  }
});
window.addEventListener("blur", stopRun);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) stopRun();
});

setInterval(() => {
  if (connected && running) {
    sendCommand("HEARTBEAT").catch((error) => setStatus(error.message));
  }
}, 300);

if ("serial" in navigator) {
  navigator.serial.addEventListener("disconnect", () => {
    if (port) disconnect();
  });
}
