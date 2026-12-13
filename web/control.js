// Manual control panel (bonus dashboard).
// Letting go of a slider sends that pose to pick_place_node (robot/control/joints),
// which checks it (joint limits, nothing below the table) and refuses commands
// while the demo runs. Gripper buttons send the normal IO-Link process data
// command (tg200/pd/out).
(() => {
  // Slider ranges in degrees. Shoulder stops at 0 deg (upper arm horizontal):
  // positive values swing the arm down into the table.
  const JOINTS = [["Base", -180, 180], ["Shoulder", -180, 0], ["Elbow", -180, 180],
                  ["Wrist 1", -180, 180], ["Wrist 2", -180, 180], ["Wrist 3", -180, 180]];
  const $ = (id) => document.getElementById(id);
  const sliders = [];
  let dragging = false;   // the user is holding a slider: don't overwrite it with the robot's pose
  let lastJoints = null;
  let locked = null;

  JOINTS.forEach(([label, min, max]) => {
    const row = document.createElement("label");
    row.className = "jrow";
    const name = document.createElement("span");
    name.textContent = label;
    const input = document.createElement("input");
    input.type = "range"; input.min = min; input.max = max; input.step = 1; input.value = 0;
    const value = document.createElement("span");
    value.className = "jval";
    input.addEventListener("input", () => { dragging = true; value.textContent = input.value + "°"; });
    input.addEventListener("change", () => { dragging = false; moveToSliders(); });   // released
    row.append(name, input, value);
    $("joints").append(row);
    sliders.push({ input, value });
  });

  function showJoints(q) {
    q.forEach((rad, i) => {
      const deg = Math.round(rad * 180 / Math.PI);
      sliders[i].input.value = deg;
      sliders[i].value.textContent = deg + "°";
    });
  }

  function setLocked(reason) {
    if (reason === locked) return;
    locked = reason;
    document.querySelectorAll("#controls button, #controls input").forEach((el) => { el.disabled = Boolean(reason); });
    $("ctl-lock").textContent = reason || "";
  }

  function status(text, ok) {
    $("ctl-status").textContent = text;
    $("ctl-status").className = ok === false ? "bad" : ok === true ? "good" : "";
  }

  const client = mqtt.connect(`ws://${location.hostname || "localhost"}:9001`, { reconnectPeriod: 2000 });
  client.on("connect", () => client.subscribe(["robot/sim/scene", "robot/control/response"]));
  client.on("close", () => setLocked("Not connected to the robot."));
  client.on("message", (topic, buf) => {
    let d; try { d = JSON.parse(buf.toString()); } catch { return; }
    if (topic === "robot/sim/scene" && Array.isArray(d.joints) && d.joints.length === 6) {
      lastJoints = d.joints;
      if (!dragging) showJoints(d.joints);
      setLocked(d.busy ? "Demo running - the controls unlock when it has finished."
                : d.moving ? "Arm moving ..." : null);
    } else if (topic === "robot/control/response") {
      status(`${d.command}: ${d.ok ? "OK" : "refused"} - ${d.detail}`, Boolean(d.ok));
      if (!d.ok && lastJoints) showJoints(lastJoints);     // sliders back to where the robot really is
    }
  });

  function send(kind, body) {
    client.publish(`robot/control/${kind}`, JSON.stringify(body || {}), { qos: 1 });
    status(`${kind}: sent ...`);
  }
  function moveToSliders() {
    send("joints", { positions: sliders.map((s) => Number(s.input.value) * Math.PI / 180) });
  }
  function gripper(close) {
    client.publish("tg200/pd/out", JSON.stringify({ CmdClose: close ? 1 : 0, CmdOpen: close ? 0 : 1 }), { qos: 1 });
    status(`gripper: ${close ? "close" : "open"} sent`, true);
  }

  $("btn-home").addEventListener("click", () => send("home"));
  $("btn-open").addEventListener("click", () => gripper(false));
  $("btn-close").addEventListener("click", () => gripper(true));
  $("btn-restart").addEventListener("click", () => send("restart_demo"));
  setLocked("Waiting for the robot ...");
})();
