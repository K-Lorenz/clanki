// Browser simulation of Clanki's tool handlers and robot state. Nothing here operates hardware.
export const TOOL_LABELS = Object.freeze({
  screwdriver: "Schraubenzieher",
  wrench: "Ringmaulschlüssel",
  t_wrench: "T-Steckschlüssel",
  ratchet: "Bit-Ratsche",
  pump_pliers: "Wasserpumpenzange",
  pliers: "Kombizange",
});
export const DEFAULT_TOLERANCE_DEG = 12;

const STARTING_ANGLES = [7, -24, 16, -18, 30, -9];
const CHIRPS = new Set([
  "curious", "happy", "excited", "confused", "disappointed", "worried",
  "surprised", "sleepy", "stopped", "offering", "picking",
]);
const SLEEP_AFTER_MS = 45000;
const TICK_MS = 50;

const newState = () => ({
  phase: "idle",
  emote: "idle",
  command: null,
  tool: null,
  lightOn: false,
  heading: 0,
  x: 0,
  y: 0,
  gripper: "home",
  progress: 0,
  phaseProgress: 0,
  running: false,
  tools: Object.entries(TOOL_LABELS).map(([id, label], index) => ({
    id, label, angle: STARTING_ANGLES[index], available: true,
  })),
});

const stage = (phase, emote, milliseconds, detail, complete = null) =>
  ({ phase, emote, milliseconds, detail, complete });

/**
 * onChange receives a snapshot. onEvent receives emote, transition and robot-status events.
 * onCommand receives a stable invocation ID and running, done, error or cancelled updates.
 */
export function createSimulator({ onChange = () => {}, onEvent = () => {}, onCommand = () => {} } = {}) {
  let state = newState();
  let voice = "idle";
  let reaction = null;
  let sleepy = false;
  let operation = null;
  let tickTimer;
  let reactionTimer;
  let sleepTimer;
  let commandId = 0;
  let disposed = false;

  function snapshot() {
    return { ...state, tools: state.tools.map((tool) => ({ ...tool })) };
  }

  function syncEmote(wake = false) {
    const active = operation?.stages[operation.index];
    const next = reaction === "stopped" ? reaction :
      active?.emote ?? reaction ?? (voice === "speaking" ? voice :
        state.gripper === "offering" ? "holding" :
          voice === "listening" ? voice : sleepy ? "sleepy" : "idle");
    const changed = state.emote !== next;
    state.emote = next;
    onChange(snapshot());
    if (changed || wake) {
      const cue = wake && next !== "surprised" ? "wake" : CHIRPS.has(next) ? next : null;
      onEvent({ type: "emote", emote: next, cue, priority: wake });
    }
  }

  function keepAwake() {
    clearTimeout(sleepTimer);
    sleepy = false;
    if (!operation && voice === "idle" && state.gripper === "home") {
      sleepTimer = setTimeout(() => {
        sleepy = true;
        syncEmote();
      }, SLEEP_AFTER_MS);
    }
  }

  function clearReaction() {
    clearTimeout(reactionTimer);
    reaction = null;
  }

  function react(emote, milliseconds = 1450, wake = false) {
    clearReaction();
    reaction = emote;
    reactionTimer = setTimeout(() => {
      clearReaction();
      if (state.phase === "stopped") state.phase = state.gripper === "home" ? "idle" : "holding";
      syncEmote();
    }, milliseconds);
    syncEmote(wake);
  }

  function report(command, status, detail) {
    onCommand({ ...command, status, detail });
  }

  function status(message) {
    onEvent({ type: "status", message });
  }

  function settle(command, commandStatus, message) {
    report(command, commandStatus, message);
    return { ok: commandStatus === "done", message };
  }

  function fail(command, message) {
    keepAwake();
    if (!operation) react("confused");
    return settle(command, "error", message);
  }

  function cancelOperation() {
    clearInterval(tickTimer);
    if (operation) updateMotion(operation.stages[operation.index], performance.now() - operation.startedAt);
    if (operation) report(operation.command, "cancelled", "Auftrag abgebrochen.");
    operation = null;
    state.running = false;
  }

  function enterStage() {
    const { command, stages, index } = operation;
    const current = stages[index];
    state.phase = current.phase;
    state.phaseProgress = 0;
    report(command, "running", current.detail);
    onEvent({ type: "transition", phase: current.phase, message: current.detail, command: command.name });
    syncEmote();
  }

  function updateMotion(part, elapsed) {
    part.move?.(Math.min(1, Math.max(0, elapsed / part.milliseconds)));
  }

  function tick() {
    const current = operation;
    if (!current) return;
    const part = current.stages[current.index];
    const elapsed = Math.max(0, performance.now() - current.startedAt);
    updateMotion(part, elapsed);
    state.phaseProgress = Math.min(1, elapsed / part.milliseconds);
    state.progress = (current.elapsed + Math.min(elapsed, part.milliseconds)) / current.duration;
    if (elapsed < part.milliseconds) {
      onChange(snapshot());
      return;
    }
    part.complete?.();
    current.index += 1;
    current.elapsed += part.milliseconds;
    if (current.index < current.stages.length) {
      current.startedAt = performance.now();
      enterStage();
      return;
    }
    clearInterval(tickTimer);
    operation = null;
    state.running = false;
    state.phase = state.gripper === "home" ? "idle" : "holding";
    state.progress = state.phaseProgress = 1;
    keepAwake();
    if (current.reaction) react(current.reaction);
    else syncEmote();
    onEvent({ type: "transition", phase: state.phase, message: current.done, command: current.command.name });
    report(current.command, "done", current.done);
    status(current.done);
  }

  function start(command, stages, message, done, reactionAfter = null) {
    clearReaction();
    state.running = true;
    state.command = command.name;
    state.progress = 0;
    operation = {
      command, stages, index: 0, elapsed: 0, startedAt: performance.now(), done, reaction: reactionAfter,
      duration: stages.reduce((total, part) => total + part.milliseconds, 0),
    };
    keepAwake();
    tickTimer = setInterval(tick, TICK_MS);
    enterStage();
    return { ok: true, message };
  }

  const approach = () => [
    stage("searching", "searching", 700, "Clanki sucht die Person."),
    stage("person_found", "happy", 800, "Clanki hat die Person gefunden und fährt auf sie zu."),
    stage("driving", "forward", 550, "Clanki fährt zur Person."),
  ];

  function alignmentStages(tools, tolerance) {
    const stages = [stage("checking", "curious", 650, "Clanki prüft die Lage auf dem Tisch.")];
    const skewed = tools.filter((tool) => Math.abs(tool.angle) > tolerance);
    if (skewed.length) {
      stages.push(stage("aligning", "picking", 650 + 200 * skewed.length, "Clanki richtet die Werkzeuge aus.", () => {
        for (const tool of skewed) tool.angle = 0;
      }));
    }
    return { stages, corrected: skewed.length };
  }

  function tolerance({ args }) {
    const value = Object.hasOwn(args, "tolerance_deg") ? args.tolerance_deg : DEFAULT_TOLERANCE_DEG;
    return Number.isFinite(value) && value >= 0 && value <= 90 ? value : null;
  }

  function findTool(id) {
    return state.tools.find((tool) => tool.available && tool.id === id);
  }

  function stopCommand(command) {
    cancelOperation();
    if (state.gripper === "home") state.tool = null;
    state.command = "stop";
    state.phase = "stopped";
    state.phaseProgress = 0;
    keepAwake();
    react("stopped");
    const message = "Gestoppt.";
    onEvent({ type: "transition", phase: "stopped", message, command: "stop" });
    return settle(command, "done", message);
  }

  const handlers = {
    bring_tool(command) {
      const tool = findTool(command.args.tool);
      if (!tool) return fail(command, "Das angefragte Werkzeug liegt nicht auf dem Tisch.");
      const degrees = tolerance(command);
      if (degrees === null) return fail(command, "Die Toleranz muss zwischen 0 und 90 Grad liegen.");
      state.tool = tool.id;
      const stages = approach();
      if (Object.hasOwn(command.args, "tolerance_deg")) stages.push(...alignmentStages([tool], degrees).stages);
      stages.push(
        stage("picking", "picking", 750, `Clanki greift nach dem Werkzeug ${tool.label}.`, () => {
          tool.available = false;
          state.gripper = "holding";
        }),
        stage("offering", "offering", 800, "Clanki reicht das Werkzeug an.", () => {
          state.gripper = "offering";
        }),
      );
      return start(command, stages, `Ich hole das Werkzeug ${tool.label}.`, "Hier, bitte. Sag „lass los“, wenn du es hast.");
    },
    come_here(command) {
      state.tool = null;
      return start(command, approach(), "Ich komme.", "Bin da.", "excited");
    },
    turn(command) {
      const { direction, degrees = 90 } = command.args;
      if (!["left", "right"].includes(direction) || !Number.isFinite(degrees) || degrees <= 0 || degrees > 360) {
        return fail(command, "Drehen braucht eine Richtung und mehr als 0 bis maximal 360 Grad.");
      }
      const initial = state.heading;
      const delta = (direction === "left" ? 1 : -1) * degrees;
      const message = `Ich drehe mich ${degrees} Grad nach ${direction === "left" ? "links" : "rechts"}.`;
      const part = stage("turning", "turn_" + direction, Math.max(200, degrees / 90 * 1000), message);
      part.move = progress => { state.heading = (initial + delta * progress + 360) % 360; };
      return start(command, [part], message, "Drehung abgeschlossen.");
    },
    move(command) {
      const { direction, distance_m = 0.25 } = command.args;
      if (!["forward", "backward"].includes(direction) || !Number.isFinite(distance_m) || distance_m <= 0 || distance_m > 1) {
        return fail(command, "Fahren braucht eine Richtung und eine Strecke über 0 bis maximal 1 Meter.");
      }
      const forward = direction === "forward";
      const message = `Ich fahre ${Number((distance_m * 100).toFixed(2))} Zentimeter ${forward ? "vorwärts" : "rückwärts"}.`;
      const part = stage("driving", forward ? "forward" : "reverse", Math.max(200, distance_m / 0.25 * 1000), message);
      const {x, y, heading} = state;
      const angle = heading * Math.PI / 180;
      const distance = forward ? distance_m : -distance_m;
      part.move = progress => {
        state.x = x + Math.cos(angle) * distance * progress;
        state.y = y + Math.sin(angle) * distance * progress;
      };
      return start(command, [part], message, "Strecke gefahren.");
    },
    set_light(command) {
      const { enabled } = command.args;
      if (typeof enabled !== "boolean") return fail(command, "Für das Licht wird Ein oder Aus benötigt.");
      if (enabled === state.lightOn) return settle(command, "done", enabled ? "Das Licht ist schon an." : "Das Licht ist schon aus.");
      state.lightOn = enabled;
      if (enabled) react("light_on", 1800);
      else if (reaction === "light_on") { clearReaction(); syncEmote(); }
      return settle(command, "done", enabled ? "Licht eingeschaltet." : "Licht ausgeschaltet.");
    },
    fistbump(command) {
      return start(command, [stage("fistbump", "fistbump", 2000, "Clanki bietet einen Fistbump an.")],
        "Hier ist meine Faust.", "Fistbump-Angebot beendet.");
    },
    release(command) {
      if (state.gripper === "home") return fail(command, "Ich halte gerade kein Werkzeug.");
      const stages = [stage("releasing", "releasing", 600, "Clanki öffnet den Greifer.", () => {
        state.gripper = "home";
        state.tool = null;
      })];
      return start(command, stages, "Ich lasse los.", "Werkzeug übergeben.", "happy");
    },
    stop: stopCommand,
    what_do_you_see(command) {
      const tools = state.tools.filter((tool) => tool.available).map((tool) => tool.label);
      keepAwake();
      react("curious", 1800);
      return settle(command, "done", `Auf dem Tisch: ${tools.join(", ") || "keine Werkzeuge"}. Vorne ist eine Person.`);
    },
    check_tool(command) {
      const tool = findTool(command.args.tool);
      if (!tool) return fail(command, "Das angefragte Werkzeug liegt nicht auf dem Tisch.");
      const degrees = tolerance(command);
      if (degrees === null) return fail(command, "Die Toleranz muss zwischen 0 und 90 Grad liegen.");
      state.tool = tool.id;
      const { stages, corrected } = alignmentStages([tool], degrees);
      const done = corrected ? `${tool.label} ist jetzt ausgerichtet.` : `${tool.label} liegt innerhalb der Toleranz.`;
      return start(command, stages, `Ich prüfe ${tool.label} mit ${degrees} Grad Toleranz.`, done, "happy");
    },
    align_all(command) {
      const degrees = tolerance(command);
      if (degrees === null) return fail(command, "Die Toleranz muss zwischen 0 und 90 Grad liegen.");
      const tools = state.tools.filter((tool) => tool.available);
      if (!tools.length) return fail(command, "Auf dem Tisch liegt kein Werkzeug zum Ausrichten.");
      state.tool = null;
      const { stages, corrected } = alignmentStages(tools, degrees);
      const done = corrected === 1 ? "Ein Werkzeug wurde ausgerichtet." :
        corrected ? `${corrected} Werkzeuge wurden ausgerichtet.` : "Alle Werkzeuge liegen innerhalb der Toleranz.";
      return start(command, stages, `Ich prüfe alle Werkzeuge mit ${degrees} Grad Toleranz.`, done, "happy");
    },
  };

  function invoke(name, params = {}) {
    if (disposed) return { ok: false, message: "Die Simulation ist beendet." };
    const valid = params !== null && typeof params === "object" && !Array.isArray(params);
    const command = { id: ++commandId, name, args: valid ? { ...params } : {} };
    if (!Object.hasOwn(handlers, name)) return fail(command, "Unbekannter Roboterbefehl.");
    if (!valid) return fail(command, "Der Befehl erwartet benannte Parameter.");
    if (name !== "stop" && name !== "what_do_you_see" && name !== "set_light") {
      if (operation) return fail(command, "Clanki führt bereits einen Auftrag aus.");
      if (state.gripper !== "home" && name !== "release") {
        return fail(command, "Clanki hält noch ein Werkzeug. Erst loslassen.");
      }
    }
    return handlers[name](command);
  }

  function setVoice(next) {
    if (disposed || next === voice || !["idle", "listening", "speaking"].includes(next)) return;
    const wake = voice === "idle" && next === "listening";
    const surprise = wake && sleepy;
    voice = next;
    keepAwake();
    if (surprise) react("surprised", 750, true);
    else syncEmote(wake);
  }

  function reset() {
    if (disposed) return;
    cancelOperation();
    clearReaction();
    state = { ...newState(), emote: state.emote };
    keepAwake();
    syncEmote();
    onEvent({ type: "transition", phase: "idle", message: "Simulation zurückgesetzt.", command: null });
  }

  function dispose() {
    disposed = true;
    clearInterval(tickTimer);
    clearTimeout(sleepTimer);
    clearReaction();
    operation = null;
    state.running = false;
  }

  keepAwake();
  return { snapshot, invoke, setVoice, stop: () => invoke("stop"), reset, dispose };
}
