(() => {
  const visual = document.querySelector("[data-swerve-route]");
  if (!visual) return;

  const canvas = visual.querySelector("canvas");
  const context = canvas.getContext("2d");
  if (!context) return;

  const replay = visual.querySelector("button");
  const reducedMotion = window.matchMedia("(prefers-reduced-motion: reduce)");
  const width = canvas.width / 2;
  const height = canvas.height / 2;
  const waypoints = [
    [62, 246],
    [154, 246],
    [220, 150],
    [332, 150],
  ];
  const missingWaypoint = [377, 70];
  const duration = 2400;
  let frame;

  function strokeRoute(points, color, dash = []) {
    context.beginPath();
    context.setLineDash(dash);
    context.moveTo(...points[0]);
    for (const point of points.slice(1)) context.lineTo(...point);
    context.strokeStyle = color;
    context.stroke();
    context.setLineDash([]);
  }

  function draw(progress) {
    context.clearRect(0, 0, width, height);

    context.lineWidth = 2;
    context.strokeStyle = "#416794";
    context.strokeRect(24, 24, width - 48, height - 48);
    context.lineWidth = 1;
    strokeRoute([[24, height / 2], [width - 24, height / 2]], "#416794", [4, 7]);

    context.lineWidth = 3;
    strokeRoute(waypoints, "#6eb8ef", [4, 8]);
    strokeRoute([waypoints.at(-1), missingWaypoint], "#f5ae77", [4, 8]);

    const [markX, markY] = missingWaypoint;
    context.beginPath();
    context.arc(markX, markY, 12, 0, Math.PI * 2);
    context.stroke();
    strokeRoute([[markX - 4, markY - 4], [markX + 4, markY + 4]], "#f5ae77");
    strokeRoute([[markX - 4, markY + 4], [markX + 4, markY - 4]], "#f5ae77");

    const lastSegment = waypoints.length - 2;
    const position = progress * (waypoints.length - 1);
    const segment = Math.min(Math.floor(position), lastSegment);
    const fraction = position - segment;
    const [startX, startY] = waypoints[segment];
    const [endX, endY] = waypoints[segment + 1];
    const x = startX + (endX - startX) * fraction;
    const y = startY + (endY - startY) * fraction;

    context.lineWidth = 4;
    strokeRoute([...waypoints.slice(0, segment + 1), [x, y]], "#bfebff");

    // A swerve chassis can rotate independently of its direction of travel.
    context.save();
    context.translate(x, y);
    context.rotate(-0.2 - Math.sin(progress * Math.PI) * 0.55);
    context.fillStyle = "#102a4b";
    context.strokeStyle = "#bfebff";
    context.lineWidth = 2;
    context.fillRect(-20, -17, 40, 34);
    context.strokeRect(-20, -17, 40, 34);

    context.fillStyle = "#bfebff";
    for (const [wheelX, wheelY] of [[-18, -15], [12, -15], [-18, 9], [12, 9]]) {
      context.fillRect(wheelX, wheelY, 6, 6);
    }
    context.font = "bold 12px monospace";
    context.textAlign = "center";
    context.textBaseline = "middle";
    context.fillText("334", 0, 0);
    context.restore();
  }

  function play() {
    cancelAnimationFrame(frame);
    if (reducedMotion.matches) {
      draw(1);
      return;
    }

    let started;
    draw(0);
    function step(now) {
      if (!visual.isConnected) return;
      started ??= now;
      const elapsed = Math.min((now - started) / duration, 1);
      const eased = elapsed * elapsed * (3 - 2 * elapsed);
      draw(eased);
      if (elapsed < 1) frame = requestAnimationFrame(step);
    }
    frame = requestAnimationFrame(step);
  }

  function syncMotionPreference() {
    replay.hidden = reducedMotion.matches;
    play();
  }

  context.scale(2, 2);
  visual.hidden = false;
  replay.addEventListener("click", play);
  reducedMotion.addEventListener("change", syncMotionPreference);
  syncMotionPreference();
})();
