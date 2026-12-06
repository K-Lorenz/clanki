import assert from 'node:assert/strict';
import test from 'node:test';
import { directCommand, quotedOrIndirect } from '../public/lab/commands.js';
import { createSimulator } from '../public/lab/simulator.js';

test('direct German commands preserve direction, units and explicit angles', () => {
  for (const [words, name, args] of [
    ['Hey Clanki, dreh dich bitte um fünfundvierzig Grad nach rechts!', 'turn', {direction:'right', degrees:45}],
    ['link', 'turn', {direction:'left', degrees:90}],
    ['Dreh dich linksherum', 'turn', {direction:'left', degrees:90}],
    ['Drehe dich 22,5 Grad nach links', 'turn', {direction:'left', degrees:22.5}],
    ['Nach rechts um dreihundertsechzig Grad', 'turn', {direction:'right', degrees:360}],
    ['Rückwärts!', 'move', {direction:'backward', distance_m:0.25}],
    ['Fahr vierzig Zentimeter vorwärts', 'move', {direction:'forward', distance_m:0.4}],
    ['Fahr einen halben Meter zurück', 'move', {direction:'backward', distance_m:0.5}],
    ['Fahre null Komma drei Meter nach vorn', 'move', {direction:'forward', distance_m:0.3}],
    ['Stopp sofort!', 'stop', {}], ['Nein, stopp!', 'stop', {}], ['Stopp, stopp!', 'stop', {}],
    ['Stopp Clanki!', 'stop', {}], ['Stopp! Stopp!', 'stop', {}], ['Gib mir einen Fistbump', 'fistbump', {}],
    ['Mach das Licht an', 'set_light', {enabled:true}], ['Licht ausschalten!', 'set_light', {enabled:false}],
    ['Komm her!', 'come_here', {}], ['Lass los!', 'release', {}], ['Was siehst du?', 'what_do_you_see', {}],
    ['Clanki, bring mir die Ratsche.', 'bring_tool', {tool:'ratchet'}], ['Hol den Schraubendreher', 'bring_tool', {tool:'screwdriver'}],
    ['Richte alle Werkzeuge aus', 'align_all', {}],
  ]) assert.deepEqual(directCommand(words), {name, args}, words);
  for (const words of ['Was bedeutet „Stopp“?', 'Fahr nicht nach rechts!', 'Wenn ich Stopp sage',
    'Sag mal Stopp', 'Kannst du dich nach links drehen?', 'Nicht das Licht ausschalten',
    'Was bedeutet um neunzig Grad drehen', 'Wie schaltet man die Lampe an']) {
    assert.equal(directCommand(words), null, words);
    assert.ok(quotedOrIndirect(words), words);
  }
  for (const words of ['Dreh das Werkzeug nach links', 'Links oder rechts', 'Ich fahre nach vorn',
    'Stoppuhr', 'Er fährt nach hinten']) assert.equal(directCommand(words), null, words);
});

test('turn and drive advance the simulated pose, and stop holds the reached position', t => {
  let now = 0;
  t.mock.method(performance, 'now', () => now);
  t.mock.timers.enable({apis:['setInterval','setTimeout']});
  const log = [];
  const sim = createSimulator({onCommand: c => log.push(c)});
  t.after(() => sim.dispose());
  function advance(ms) { now += ms; t.mock.timers.tick(ms); }
  assert.ok(sim.invoke('turn', {direction:'left'}).ok);
  assert.equal(sim.snapshot().emote, 'turn_left');
  advance(1000);
  assert.equal(sim.snapshot().heading, 90);
  assert.ok(sim.invoke('move', {direction:'backward', distance_m:1}).ok);
  advance(600);
  assert.ok(sim.invoke('stop').ok);
  const stopped = sim.snapshot();
  assert.equal(stopped.emote, 'stopped');
  assert.equal(stopped.running, false);
  assert.ok(Math.abs(stopped.y + 0.15) < 1e-8);
  advance(5000);
  assert.equal(sim.snapshot().y, stopped.y);
  assert.ok(log.some(c => c.name === 'move' && c.status === 'cancelled'));
  for (const args of [{direction:'forward', distance_m:1.1},{direction:'other'}]) assert.equal(sim.invoke('move',args).ok,false);
  for (const degrees of [0, -20, 361, '45']) assert.equal(sim.invoke('turn',{direction:'left',degrees}).ok,false);
});

test('come and bring greet the person once on acquisition, then show movement', t => {
  let now = 0;
  t.mock.method(performance, 'now', () => now);
  t.mock.timers.enable({apis:['setInterval','setTimeout']});
  const step = ms => { now += ms; t.mock.timers.tick(ms); };
  for (const [command, args, afterApproach] of [
    ['come_here', {}, 'excited'], ['bring_tool', {tool:'ratchet'}, 'picking'],
  ]) {
    const emotes = [];
    const sim = createSimulator({onEvent: event => {
      if (event.type === 'emote') emotes.push([event.emote, event.cue]);
    }});
    t.after(() => sim.dispose());
    assert.ok(sim.invoke(command, args).ok);
    step(700);
    assert.equal(sim.snapshot().phase, 'person_found');
    assert.equal(sim.snapshot().emote, 'happy');
    step(800);
    assert.deepEqual(emotes, [['searching', null], ['happy', 'happy'], ['forward', null]]);
    step(550);
    assert.equal(sim.snapshot().emote, afterApproach);
    sim.dispose();
  }
});

test('stop cancels the approach before and after the person is found', t => {
  let now = 0;
  t.mock.method(performance, 'now', () => now);
  t.mock.timers.enable({apis:['setInterval','setTimeout']});
  const step = ms => { now += ms; t.mock.timers.tick(ms); };
  for (const elapsed of [300, 700]) {
    const emotes = [];
    const sim = createSimulator({onEvent: event => {
      if (event.type === 'emote') emotes.push(event.emote);
    }});
    t.after(() => sim.dispose());
    sim.invoke('come_here');
    step(elapsed);
    sim.stop();
    assert.equal(sim.snapshot().emote, 'stopped');
    step(5000);
    assert.equal(sim.snapshot().running, false);
    assert.equal(emotes.filter(clip => clip === 'happy').length, elapsed < 700 ? 0 : 1);
    assert.ok(!emotes.includes('forward'));
    sim.dispose();
  }
});

test('light and fistbump expressions and tool delivery use a fixed tabletop', t => {
  let now = 0;
  t.mock.method(performance, 'now', () => now);
  t.mock.timers.enable({apis:['setInterval','setTimeout']});
  const phases = [];
  const sim = createSimulator({onEvent: e => { if (e.type === 'transition') phases.push(e.phase); }});
  t.after(() => sim.dispose());
  const step = ms => { now += ms; t.mock.timers.tick(ms); };
  assert.equal(sim.invoke('set_table', {level:'low'}).ok, false);
  assert.ok(sim.invoke('set_light',{enabled:true}).ok);
  assert.equal(sim.snapshot().emote, 'light_on');
  assert.equal(sim.snapshot().lightOn, true);
  step(1800);
  assert.equal(sim.snapshot().emote, 'idle');
  assert.ok(sim.invoke('set_light',{enabled:false}).ok);
  assert.equal(sim.snapshot().lightOn, false);
  assert.ok(sim.invoke('fistbump').ok);
  assert.equal(sim.snapshot().emote, 'fistbump');
  step(2000);
  assert.equal(sim.snapshot().running, false);
  assert.ok(sim.invoke('bring_tool',{tool:'pliers'}).ok);
  for (let i=0; i<10; i++) step(1600);
  assert.equal(sim.snapshot().gripper, 'offering');
  assert.ok(sim.invoke('release').ok);
  step(650);
  assert.equal(sim.snapshot().gripper,'home');
  assert.ok(sim.invoke('what_do_you_see').ok);
  assert.ok(sim.invoke('align_all').ok);
  assert.ok(phases.includes('checking'));
  assert.ok(phases.includes('picking') && phases.includes('offering') && phases.includes('releasing'));
  assert.ok(!phases.some(p => /raising|lowering/.test(p)));
});
