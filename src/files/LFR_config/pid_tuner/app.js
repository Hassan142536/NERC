"use strict";

const byId = (id) => document.getElementById(id);
const encoder = new TextEncoder();
const decoder = new TextDecoder();

const sliders = {
  kp: byId("kp"),
  ki: byId("ki"),
  kd: byId("kd"),
  headingKp: byId("headingKp"),
  motorPwm: byId("motorPwm")
};

let port = null;
let reader = null;
let writer = null;
let commandQueue = Promise.resolve();
let connected = false;
let telemetrySeen = false;
let remoteRunActive = false;
let manualMode = false;
let activeDirection = null;
let receiveBuffer = "";
let pidTimer = null;
let headingTimer = null;
let pwmTimer = null;

function setConnectionState(message, isConnected) {
  const state = byId("connectionState");
  state.textContent = message;
  state.classList.toggle("connected", isConnected);
  byId("connectButton").textContent = isConnected ? "Disconnect" : "Connect USB";
  for (const id of [
    "calibrateButton", "runButton", "manualButton", "stopButton",
    "clearCounterButton", "manualStopButton", "savePidButton"
  ]) {
    byId(id).disabled = !isConnected;
  }
  document.querySelectorAll("[data-direction]").forEach((button) => {
    button.disabled = !isConnected;
  });
}

function setStatus(message) {
  byId("robotStatus").textContent = message || "--";
}

function updateSliderLabels() {
  byId("kpValue").value = Number(sliders.kp.value).toFixed(3);
  byId("kiValue").value = Number(sliders.ki.value).toFixed(3);
  byId("kdValue").value = Number(sliders.kd.value).toFixed(3);
  byId("headingKpValue").value = Number(sliders.headingKp.value).toFixed(2);
  byId("motorPwmValue").value = sliders.motorPwm.value;
}

function sendCommand(command) {
  if (!writer) {
    return Promise.reject(new Error("Connect to the Arduino first."));
  }

  const activeWriter = writer;
  const pendingWrite = commandQueue.then(() =>
    activeWriter.write(encoder.encode(`${command}\n`))
  );
  commandQueue = pendingWrite.catch((error) => {
    setStatus(`Serial write failed: ${error.message}`);
  });
  return pendingWrite;
}

function handleTelemetry(line) {
  const fields = line.split(",");
  if (fields[0] !== "@T" || fields.length < 16) return;

  const mode = fields[1];
  byId("mode").textContent = mode;
  byId("junctions").textContent = `${fields[2]} / ${fields[3]}`;
  byId("linePosition").textContent = fields[4];
  byId("yaw").textContent = `${fields[5]}°`;
  byId("leftPwm").textContent = fields[6];
  byId("rightPwm").textContent = fields[7];
  byId("calibration").textContent = fields[8] === "1" ? "Ready" : "Needed";
  setStatus(fields[15]);
  manualMode = mode === "MANUAL";
  remoteRunActive = mode === "RUN" || manualMode;
  if (!manualMode) activeDirection = null;

  if (!telemetrySeen) {
    sliders.kp.value = fields[9];
    sliders.ki.value = fields[10];
    sliders.kd.value = fields[11];
    sliders.headingKp.value = fields[12];
    sliders.motorPwm.value = fields[13];
    byId("junctionTarget").value = fields[3];
    updateSliderLabels();
    telemetrySeen = true;
  }
}

function handleSerialLine(line) {
  if (line.startsWith("@T,")) {
    handleTelemetry(line);
  } else if (line.startsWith("@ACK,")) {
    const acknowledgement = line.slice(5);
    if (acknowledgement === "MANUAL") {
      manualMode = true;
      remoteRunActive = true;
    } else if (acknowledgement === "STOP" || acknowledgement === "CLEAR") {
      manualMode = false;
      remoteRunActive = false;
      activeDirection = null;
    } else if (acknowledgement === "RELEASE") {
      activeDirection = null;
    }
    setStatus(acknowledgement);
  } else if (line.startsWith("@ERR,")) {
    setStatus(`Error: ${line.slice(5)}`);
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
        if (line) handleSerialLine(line);
        newline = receiveBuffer.indexOf("\n");
      }
    }
  } catch (error) {
    if (connected) setStatus(`Serial read failed: ${error.message}`);
  }
}

async function connect() {
  if (!("serial" in navigator)) {
    setStatus("Use Chrome or Edge on localhost for Web Serial.");
    return;
  }

  try {
    port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200 });
    reader = port.readable.getReader();
    writer = port.writable.getWriter();
    connected = true;
    telemetrySeen = false;
    receiveBuffer = "";
    setConnectionState("Connected · 115200 baud", true);
    setStatus("Waiting for Arduino telemetry");
    readSerial(reader);
  } catch (error) {
    setStatus(`Connection failed: ${error.message}`);
    await disconnect();
  }
}

async function disconnect() {
  if (writer && remoteRunActive) {
    try {
      await sendCommand("STOP");
    } catch (error) {
      console.warn("Could not send STOP before closing the port.", error);
    }
  }

  connected = false;
  remoteRunActive = false;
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
    try { await port.close(); } catch (error) {
      setStatus(`Port close failed: ${error.message}`);
    }
  }
  port = null;
  setConnectionState("Disconnected", false);
}

function scheduleUpdate(kind) {
  if (kind === "pid") {
    clearTimeout(pidTimer);
    pidTimer = setTimeout(() => {
      sendCommand(`PID,${sliders.kp.value},${sliders.ki.value},${sliders.kd.value}`)
        .catch((error) => setStatus(error.message));
    }, 100);
  } else if (kind === "heading") {
    clearTimeout(headingTimer);
    headingTimer = setTimeout(() => {
      sendCommand(`HEADING,${sliders.headingKp.value}`)
        .catch((error) => setStatus(error.message));
    }, 100);
  } else if (kind === "pwm") {
    clearTimeout(pwmTimer);
    pwmTimer = setTimeout(async () => {
      try {
        await sendCommand(`PWM,${sliders.motorPwm.value}`);
        if (manualMode && activeDirection) {
          await sendCommand(`MOVE,${activeDirection},${sliders.motorPwm.value}`);
        }
      } catch (error) {
        setStatus(error.message);
      }
    }, 100);
  }
}

for (const id of ["kp", "ki", "kd"]) {
  sliders[id].addEventListener("input", () => {
    updateSliderLabels();
    scheduleUpdate("pid");
  });
}
sliders.headingKp.addEventListener("input", () => {
  updateSliderLabels();
  scheduleUpdate("heading");
});
sliders.motorPwm.addEventListener("input", () => {
  updateSliderLabels();
  scheduleUpdate("pwm");
});

byId("connectButton").addEventListener("click", () => {
  if (connected) disconnect();
  else connect();
});

byId("calibrateButton").addEventListener("click", () => {
  sendCommand("CAL").catch((error) => setStatus(error.message));
});

byId("runButton").addEventListener("click", async () => {
  if (manualMode) {
    setStatus("Stop manual mode before starting line-following.");
    return;
  }
  const target = Number(byId("junctionTarget").value);
  if (!Number.isInteger(target) || target < 1 || target > 255) {
    setStatus("Junction target must be an integer from 1 to 255.");
    return;
  }
  try {
    await sendCommand(`TARGET,${target}`);
    await sendCommand("RUN");
  } catch (error) {
    setStatus(error.message);
  }
});

byId("manualButton").addEventListener("click", async () => {
  if (byId("mode").textContent === "RUN" || byId("mode").textContent === "CALIBRATION") {
    setStatus("Stop the current mode before starting manual drive.");
    return;
  }
  const target = Number(byId("junctionTarget").value);
  if (!Number.isInteger(target) || target < 1 || target > 255) {
    setStatus("Junction target must be an integer from 1 to 255.");
    return;
  }
  try {
    await sendCommand(`TARGET,${target}`);
    await sendCommand("MANUAL");
  } catch (error) {
    setStatus(error.message);
  }
});

byId("junctionTarget").addEventListener("change", () => {
  const target = Number(byId("junctionTarget").value);
  if (!Number.isInteger(target) || target < 1 || target > 255) {
    setStatus("Junction target must be an integer from 1 to 255.");
    return;
  }
  sendCommand(`TARGET,${target}`).catch((error) => setStatus(error.message));
});

byId("stopButton").addEventListener("click", () => {
  activeDirection = null;
  manualMode = false;
  sendCommand("STOP").catch((error) => setStatus(error.message));
});

byId("manualStopButton").addEventListener("click", () => {
  releaseManualDrive();
});

byId("clearCounterButton").addEventListener("click", () => {
  activeDirection = null;
  manualMode = false;
  sendCommand("CLEAR").catch((error) => setStatus(error.message));
});

byId("savePidButton").addEventListener("click", () => {
  sendCommand("SAVE_PID").catch((error) => setStatus(error.message));
});

function startManualDrive(direction) {
  if (!connected) return;
  if (!manualMode) {
    setStatus("Select Manual WASD first.");
    return;
  }
  if (activeDirection === direction) return;
  activeDirection = direction;
  sendCommand(`MOVE,${direction},${sliders.motorPwm.value}`)
    .catch((error) => setStatus(error.message));
}

function releaseManualDrive() {
  if (!activeDirection) return;
  activeDirection = null;
  if (connected) {
    sendCommand("RELEASE").catch((error) => setStatus(error.message));
  }
}

function isTypingTarget(target) {
  return target instanceof HTMLElement &&
    (target.isContentEditable ||
     ["INPUT", "TEXTAREA", "SELECT"].includes(target.tagName));
}

window.addEventListener("keydown", (event) => {
  if (isTypingTarget(event.target)) return;
  const key = event.key.toLowerCase();
  if (["w", "a", "s", "d"].includes(key)) {
    event.preventDefault();
    startManualDrive(key.toUpperCase());
  } else if (event.code === "Space") {
    event.preventDefault();
    activeDirection = null;
    manualMode = false;
    if (connected) sendCommand("STOP").catch((error) => setStatus(error.message));
  }
});

window.addEventListener("keyup", (event) => {
  if (activeDirection && event.key.toUpperCase() === activeDirection) {
    releaseManualDrive();
  }
});
window.addEventListener("blur", releaseManualDrive);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) releaseManualDrive();
});

document.querySelectorAll("[data-direction]").forEach((button) => {
  const direction = button.dataset.direction;
  button.addEventListener("pointerdown", (event) => {
    event.preventDefault();
    startManualDrive(direction);
  });
  button.addEventListener("pointerup", releaseManualDrive);
  button.addEventListener("pointerleave", releaseManualDrive);
});

setInterval(() => {
  if (connected && remoteRunActive) {
    sendCommand("HEARTBEAT").catch((error) => setStatus(error.message));
  }
}, 500);

navigator.serial?.addEventListener("disconnect", () => {
  if (port) disconnect();
});
