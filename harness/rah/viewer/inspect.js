(() => {
  const data = JSON.parse(
    document.getElementById("inspectionData").textContent,
  );
  const { frames, findings, marks } = data,
    api = window.armature.spectator;
  const el = (name) => document.getElementById("ev" + name);
  const text = (id, value) => (el(id).textContent = value);
  const mm = (v) => (v == null ? "—" : (1000 * v).toFixed(2) + " mm");
  const loads = (v) =>
    v ? v.map((n) => n.toFixed(2)).join(" / ") + " N" : "—";
  const scrub = el("Scrub"),
    feeds = Object.create(null);
  let tick = data.focusStep,
    local = true,
    playing = false,
    startTime,
    startTick,
    event;
  document.title = "Armature · " + data.task + " · seed " + data.seed;
  text(
    "Task",
    data.robot.toUpperCase() +
      " / " +
      data.task +
      " · seed " +
      data.seed +
      " · " +
      data.outcome,
  );
  const quality = document.getElementById("displayQuality");
  if (quality) {
    quality.setAttribute("aria-label", "Rendering quality");
    el("Task").after(quality);
    if (quality.querySelector('option[value="photoreal"]')) {
      quality.value = "photoreal";
      quality.dispatchEvent(new Event("change"));
    }
  }
  api.show(frames[tick], true);
  for (const camera of frames[0].cameras) {
    const figure = document.createElement("figure"),
      caption = document.createElement("figcaption");
    const canvas = document.createElement("canvas");
    canvas.width = 320;
    canvas.height = 240;
    feeds[camera.name] = canvas;
    caption.textContent = camera.name;
    const image = document.createElement("img");
    image.hidden = true;
    image.alt = camera.name + " policy capture";
    figure.append(canvas, image, caption);
    el("Feeds").append(figure);
  }
  const samples = data.captures || [],
    selector = el("Sample");
  if (samples.length) {
    selector.hidden = false;
    selector.add(new Option("Recorded policy views · " + samples.length, ""));
    samples.forEach((sample, i) =>
      selector.add(new Option(sample.step + " · " + sample.camera, i)),
    );
    selector.onchange = () => {
      if (selector.value !== "") seek(samples[+selector.value].step);
    };
  }
  for (const note of [
    ...data.uncertainty,
    "Policy RGB labels indicate the recorded image at that tick. Other views use the Studio renderer.",
    ...(data.omittedCaptures
      ? [
          data.omittedCaptures +
            " images omitted at the 32 MiB encoded capture limit.",
        ]
      : []),
    "Green shows the block pose at acquisition. Blue normals face into the tracked block. Orange force vectors act on that block, scaled at 40 mm/N and capped at 120 mm.",
    "Jaw order · " + data.jaws.join(" / "),
    "Model SHA-256 · " + data.modelHash,
  ]) {
    const p = document.createElement("p");
    p.textContent = note;
    el("Notes").append(p);
  }
  const options = el("Jump");
  const labels = { closed_grasp_loss: "Closed grasp lost", release: "Release" };
  for (const f of findings)
    options.add(
      new Option(
        f.step + " · " + (labels[f.kind] || f.kind) + " · " + f.object,
        f.step,
      ),
    );
  if (!findings.length) options.add(new Option("No hold transitions", tick));
  const policy = el("Policy");
  policy.add(new Option("Start", 0));
  for (const m of marks)
    policy.add(new Option(m.step + " · " + m.label, m.step));
  const colors = ["#c3ef74", "#78ccff"];
  const object = (f, name) => f.objects.find((o) => o.name === name);
  function signal(f, i) {
    switch (el("Signal").selectedIndex) {
      case 0:
        return f.jawLoadsN?.[i];
      case 1:
        return f.slipM == null ? null : f.slipM * 1000;
      case 2:
        return object(f, event?.object || f.objects[0].name).position[1] * 1000;
    }
  }
  function x(t) {
    return (900 * (t - Number(scrub.min))) / Math.max(1, scrub.max - scrub.min);
  }
  function chart() {
    const rows = frames.slice(+scrub.min, Number(scrub.max) + 1);
    const lines = colors
      .slice(0, el("Signal").selectedIndex === 0 ? 2 : 1)
      .map((_, i) => rows.map((f) => signal(f, i)));
    const peak = Math.max(0.001, ...lines.flat().filter(Number.isFinite));
    const units = ["N", "mm", "mm"][el("Signal").selectedIndex];
    text(
      "Legend",
      (lines.length === 2 ? "Jaw 1 / 2 · " : "") +
        "Peak " +
        peak.toFixed(2) +
        " " +
        units,
    );
    const plot = el("Plot");
    plot.replaceChildren();
    function path(d, stroke, width = 2) {
      const p = document.createElementNS("http://www.w3.org/2000/svg", "path");
      for (const [k, v] of Object.entries({
        d,
        stroke,
        fill: "none",
        "stroke-width": width,
        "vector-effect": "non-scaling-stroke",
      }))
        p.setAttribute(k, v);
      plot.append(p);
      return p;
    }
    for (const m of marks) path("M" + x(m.step) + " 0v66", "#344653", 1);
    for (const f of findings) path("M" + x(f.step) + " 0v66", "#f59d67", 2);
    lines.forEach((values, i) => {
      let d = "",
        next = "M";
      values.forEach((v, k) => {
        if (!Number.isFinite(v)) {
          next = "M";
          return;
        }
        d += next + x(rows[k].step) + " " + (62 - (56 * v) / peak);
        next = "L";
      });
      path(d, colors[i], i ? 1.6 : 3);
    });
    path("M0 0v66", "white").id = "evCursor";
    cursor();
  }
  function cursor() {
    el("Cursor").setAttribute("transform", "translate(" + x(tick) + " 0)");
  }
  function range() {
    scrub.min = local ? Math.max(0, tick - 60) : 0;
    scrub.max = local
      ? Math.min(frames.length - 1, tick + 60)
      : frames.length - 1;
    text("Zoom", local ? "Whole run" : "±2 seconds");
    chart();
  }
  function focus() {
    const f = frames[tick],
      part = object(f, event?.object || f.trackedObject) || f.objects[0];
    const [a, b, c] = part.position;
    api.focus([a, b + 0.035, c], data.robot === "panda" ? 0.38 : 0.26);
  }
  function show(n) {
    tick = Math.max(0, Math.min(frames.length - 1, n));
    if (tick < +scrub.min || tick > +scrub.max) range();
    const f = frames[tick];
    api.show(f);
    const tracked = f.trackedObject || event?.object;
    const from =
      f.acquiredStep ??
      (event?.object === tracked && tick >= event.acquiredStep
        ? event.acquiredStep
        : null);
    api.inspectOverlays({
      object: tracked,
      ghost:
        el("Ghost").checked && from != null
          ? object(frames[from], tracked)
          : null,
      normals: el("Normals").checked,
      forces: el("Forces").checked,
    });
    api.previews(feeds);
    const wanted = samples[selector.value];
    if (wanted?.step !== tick) selector.value = "";
    for (const [name, canvas] of Object.entries(feeds)) {
      const image = canvas.nextElementSibling,
        caption = image.nextElementSibling;
      const sample =
        wanted?.step === tick && wanted.camera === name
          ? wanted
          : samples.find((s) => s.step === tick && s.camera === name);
      image.hidden = !sample;
      if (sample) image.src = "data:image/png;base64," + sample.rgb_png;
      caption.textContent =
        name + (sample ? " · policy RGB" : " · reconstructed");
      caption.classList.toggle("sensor", !!sample);
    }
    const activeMark = marks.findLastIndex((m) => m.step <= tick);
    text("Mark", marks[activeMark]?.label || f.mark || "Start");
    text(
      "Time",
      f.stamp.toFixed(3) + " s · tick " + tick + " / " + (frames.length - 1),
    );
    text(
      "Part",
      f.trackedObject
        ? f.trackedObject + (f.held ? " · held" : " · no hold")
        : "—",
    );
    text(
      "Jaw",
      (f.units.gripper === "m"
        ? mm(f.gripper)
        : f.gripper.toFixed(3) + " rad") +
        (f.gripperOpen ? " · open" : " · closed"),
    );
    text("Loads", loads(f.jawLoadsN));
    text("Slip", mm(f.slipM));
    el("Joints").replaceChildren();
    for (const [i, q] of f.q.entries()) {
      const row = el("Joints").insertRow();
      row.insertCell().textContent = "J" + (i + 1);
      for (const v of [f.target[i], f.ctrl[i], q, f.velocity[i], f.torques[i]])
        row.insertCell().textContent = v.toFixed(3);
    }
    policy.selectedIndex = activeMark + 1;
    scrub.value = tick;
    cursor();
  }
  function pause() {
    playing = false;
    text("Play", "▶ Play");
  }
  function seek(i) {
    pause();
    show(i);
  }
  function jump(n) {
    tick = n;
    event = findings.find((f) => f.step === n);
    options.value = n;
    text(
      "Evidence",
      event
        ? "At tick " +
            n +
            ", jaw loads changed from " +
            loads(event.previousJawLoadsN) +
            " to " +
            loads(event.jawLoadsN) +
            ". The block dropped " +
            mm(event.dropM) +
            " by tick " +
            event.dropStep +
            "."
        : "Review policy marks and joint tracking throughout this episode.",
    );
    el("Quick").replaceChildren();
    if (event)
      for (const [label, i] of [
        ["Acquired", event.acquiredStep],
        ["Event", n],
        ["Low point", event.dropStep],
      ]) {
        const b = document.createElement("button");
        b.textContent = label + " " + i;
        b.onclick = () => {
          seek(i);
          focus();
        };
        el("Quick").append(b);
      }
    range();
    seek(n);
    focus();
  }
  function play(now) {
    if (!playing) return;
    const n =
      startTick +
      Math.floor(
        ((now - startTime) * Number(el("Speed").value)) /
          1000 /
          (frames[1]?.stamp || 1),
      );
    if (n !== tick) show(n);
    if (tick >= frames.length - 1) pause();
    else requestAnimationFrame(play);
  }
  el("Play").onclick = () => {
    if (playing) return pause();
    if (tick === frames.length - 1) show(0);
    playing = true;
    startTick = tick;
    startTime = performance.now();
    text("Play", "Ⅱ Pause");
    requestAnimationFrame(play);
  };
  el("Speed").onchange = () => {
    startTick = tick;
    startTime = performance.now();
  };
  el("Prev").onclick = () => seek(tick - 1);
  el("Next").onclick = () => seek(tick + 1);
  el("Wide").onclick = () =>
    api.focus([-0.075, 0.21, 0], data.robot === "panda" ? 1.8 : 0.82);
  el("Focus").onclick = focus;
  el("Zoom").onclick = () => {
    local = !local;
    range();
    scrub.value = tick;
  };
  el("Signal").onchange = chart;
  el("Plot").onclick = (e) => {
    const box = el("Plot").getBoundingClientRect();
    seek(
      Math.round(
        +scrub.min +
          ((scrub.max - scrub.min) * (e.clientX - box.left)) / box.width,
      ),
    );
  };
  for (const key of ["Ghost", "Forces", "Normals"])
    el(key).onchange = () => show(tick);
  scrub.oninput = () => seek(+scrub.value);
  options.onchange = () => jump(+options.value);
  policy.onchange = () => {
    seek(+policy.value);
    el("Wide").click();
  };
  jump(tick);
})();
