// Manual control panel (bonus dashboard).
// Arm commands go to pick_place_node (robot/control/...), which checks them
// (joint limits, table) and refuses them while the demo is running.
// Gripper buttons send the normal IO-Link process data command (tg200/pd/out).
(() => {
  const NAMES = ["Base", "Shoulder", "Elbow", "Wrist 1", "Wrist 2", "Wrist 3"];
  const $ = (id) => document.getElementById(id);
  const sliders = [];
  let dirty = false;      // the user moved a slider: stop following the robot until Move / Sync
  let lastJoints = null;
  let busy = true;

  for (let i = 0; i < 6; i++) {
    const row = document.createElement("label");
    row.className = "jrow";
    const name = document.createElement("span");
    name.textContent = NAMES[i];
    const input = document.createElement("input");
    input.type = "range"; input.min = -180; input.max = 180; input.step = 1; input.value = 0;
    const value = document.createElement("span");
    value.className = "jval";
    input.addEventListener("input", () => { dirty = true; value.textContent = input.value + "°"; });
    row.append(name, input, value);
    $("joints").append(row);
    sliders.push({ input, value });
  }

  function showJoints(q) {
    q.forEach((rad, i) => {
      const deg = Math.round(rad * 180 / Math.PI);
      sliders[i].input.value = deg;
      sliders[i].value.textContent = deg + "°";
    });
  }

  function setBusy(b) {
    busy = b;
    document.querySelectorAll("#controls button, #controls input").forEach((el) => { el.disabled = b; });
    $("ctl-lock").textContent = b ? "Demo running - the controls unlock when it has finished." : "";
  }

  function status(text, ok) {
    $("ctl-status").textContent = text;
    $("ctl-status").className = ok === false ? "bad" : ok === true ? "good" : "";
  }

  const client = mqtt.connect(`ws://${location.hostname || "localhost"}:9001`, { reconnectPeriod: 2000 });
  client.on("connect", () => client.subscribe(["robot/sim/scene", "robot/control/response"]));
  client.on("message", (topic, buf) => {
    let d; try { d = JSON.parse(buf.toString()); } catch { return; }
    if (topic === "robot/sim/scene" && Array.isArray(d.joints) && d.joints.length === 6) {
      lastJoints = d.joints;
      if (!dirty) showJoints(d.joints);
      if (Boolean(d.busy) !== busy) setBusy(Boolean(d.busy));
    } else if (topic === "robot/control/response") {
      status(`${d.command}: ${d.ok ? "OK" : "refused"} - ${d.detail}`, Boolean(d.ok));
    }
  });

  function send(kind, body) {
    client.publish(`robot/control/${kind}`, JSON.stringify(body || {}), { qos: 1 });
    status(`${kind}: sent ...`);
  }
  function gripper(close) {
    client.publish("tg200/pd/out", JSON.stringify({ CmdClose: close ? 1 : 0, CmdOpen: close ? 0 : 1 }), { qos: 1 });
    status(`gripper: ${close ? "close" : "open"} sent`);
  }

  $("btn-move").addEventListener("click", () => {
    dirty = false;
    send("joints", { positions: sliders.map((s) => Number(s.input.value) * Math.PI / 180) });
  });
  $("btn-sync").addEventListener("click", () => { dirty = false; if (lastJoints) showJoints(lastJoints); });
  $("btn-home").addEventListener("click", () => { dirty = false; send("home"); });
  $("btn-open").addEventListener("click", () => gripper(false));
  $("btn-close").addEventListener("click", () => gripper(true));
  $("btn-restart").addEventListener("click", () => send("restart_demo"));
  setBusy(true);
})();
