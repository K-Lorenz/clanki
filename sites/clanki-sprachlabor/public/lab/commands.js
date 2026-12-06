import { TOOL_LABELS } from './simulator.js';

// Recognize fully stated direct instructions before waiting for a model tool call.
const small = ['null', 'eins', 'zwei', 'drei', 'vier', 'fuenf', 'sechs', 'sieben', 'acht', 'neun',
  'zehn', 'elf', 'zwoelf', 'dreizehn', 'vierzehn', 'fuenfzehn', 'sechzehn', 'siebzehn',
  'achtzehn', 'neunzehn'];
const tens = ['', '', 'zwanzig', 'dreissig', 'vierzig', 'fuenfzig', 'sechzig', 'siebzig', 'achtzig', 'neunzig'];

function germanNumber(n) {
  if (n < 20) return small[n];
  if (n < 100) {
    const ones = n % 10;
    return (ones ? (ones === 1 ? 'ein' : small[ones]) + 'und' : '') + tens[Math.floor(n / 10)];
  }
  const hundreds = Math.floor(n / 100);
  return (hundreds === 1 ? 'ein' : small[hundreds]) + 'hundert' + (n % 100 ? germanNumber(n % 100) : '');
}

const numbers = new Map([['ein', 1], ['eine', 1], ['einen', 1], ['einem', 1], ['zwo', 2]]);
for (let n = 0; n <= 360; n++) {
  const word = germanNumber(n);
  numbers.set(word, n);
  if (word.startsWith('einhundert')) numbers.set(word.slice(3), n);
}

function amount(text) {
  const word = text.replaceAll(' ', '');
  if (/^-?\d+(?:[.,]\d+)?$/.test(word)) return Number(word.replace(',', '.'));
  if (numbers.has(word)) return numbers.get(word);
  if (/^(?:ein(?:en)?)?halb(?:en|er|es)?$/.test(word)) return 0.5;
  const parts = text.split(/\s+komma\s+/);
  if (parts.length !== 2) return NaN;
  const front = amount(parts[0]);
  const digits = parts[1].split(' ').map(value => numbers.get(value) ?? (/^\d$/.test(value) ? Number(value) : NaN));
  if (!Number.isInteger(front) || !digits.every(n => Number.isInteger(n) && n >= 0 && n <= 9)) return NaN;
  return Number(front + '.' + digits.join(''));
}

function folded(text) {
  return String(text).normalize('NFC').toLowerCase().replaceAll('ä', 'ae').replaceAll('ö', 'oe')
    .replaceAll('ü', 'ue').replaceAll('ß', 'ss').trim();
}

const toolNames = new Map(Object.entries(TOOL_LABELS).map(([id, label]) => [folded(label), id]));
for (const [label, id] of Object.entries({
  ratsche: 'ratchet', bitratsche: 'ratchet', schraubendreher: 'screwdriver',
  schraubenschluessel: 'wrench', maulschluessel: 'wrench', 't-schluessel': 't_wrench',
})) toolNames.set(label, id);

export function quotedOrIndirect(text) {
  const words = folded(text);
  return /[?"'„“”«»‹›‘’]/.test(text) ||
    /\b(?:nicht|kein(?:e|en|em|er|es)?|niemals|never|not|warum|wieso|weshalb|wenn|falls|bedeutet|zitiere|erklaer(?:e)?|beispiel|wiederhole)\b/.test(words) ||
    /^(?:(?:hey\s+)?clanki[, ]+)?(?:was|wer|wie|wo|wann|kann(?:st)?|koennte(?:st)?|soll(?:te)?|sag(?:e)?|what|how|why|would|could)\b/.test(words);
}

function turnOrMove(text, turning) {
  const directions = turning ? /\b(links?|rechts?|left|right)\b/ : /\b(vorwaerts|vor(?:ne?)?|voraus|rueckwaerts|zurueck|hinten|forward|backwards?|back)\b/;
  const match = directions.exec(text);
  if (!match) return null;
  const direction = turning ? (/^(?:link|left)/.test(match[1]) ? 'left' : 'right') :
    (/^(?:vor|forward)/.test(match[1]) ? 'forward' : 'backward');
  let rest = text.slice(0, match.index) + ' ' + text.slice(match.index + match[0].length);
  const allowed = turning
    ? /\b(?:dreh(?:e|en)?|wend(?:e|en)?|rotier(?:e|en)?|fahr(?:e|en)?|turn|dich|nach|herum|rum|um|by|to|the)\b/g
    : /\b(?:fahr(?:e|en)?|roll(?:e|en)?|geh(?:e|en)?|beweg(?:e|en)?|move|drive|go|dich|nach|um)\b/g;
  rest = rest.replace(allowed, ' ').replace(/\s+/g, ' ').trim();
  if (turning) {
    const degrees = rest ? amount(rest.replace(/(?:\s*(?:grad|degrees?|°))$/, '').trim()) : 90;
    return Number.isFinite(degrees) ? {name: 'turn', args: {direction, degrees}} : null;
  }
  let metres = 0.25;
  if (rest) {
    const unit = /^(.+?)\s*(cm|zentimetern?|m|metern?)$/.exec(rest);
    if (!unit) return null;
    metres = amount(unit[1].trim()) / (/^(?:cm|zenti)/.test(unit[2]) ? 100 : 1);
  }
  return Number.isFinite(metres) ? {name: 'move', args: {direction, distance_m: metres}} : null;
}

export function directCommand(input) {
  const text = folded(input).replace(/[.!?]+$/, '').replace(/(?<!\d),|,(?!\d)/g, ' ')
    .replace(/^(?:(?:hey|hallo)\s+)?(?:clanki|clanky|claenki)\b/, '')
    .replace(/\b(links|rechts)(?:herum|rum)\b/g, '$1')
    .replace(/\b(?:bitte|mal|please)\b/g, ' ').replace(/\s+/g, ' ').trim();
  if (/^(?:was siehst du|welche werkzeuge siehst du|schau auf den tisch)$/.test(text)) return {name:'what_do_you_see',args:{}};
  if (quotedOrIndirect(input)) return null;
  const stopText = text.replace(/[!.]+/g, ' ').replace(/^nein\b/, '').trim()
    .replace(/\s+(?:clanki|clanky|claenki)$/, '').replace(/\s+/g, ' ');
  if (/^(?:(?:sofort|jetzt) )?(?:stopp?(?: stopp?)*|stoppe|halt|anhalten|halt(?:e)? an|bleib stehen|stehen bleiben|notstopp)(?: (?:sofort|jetzt))?$/.test(stopText)) return {name: 'stop', args: {}};
  if (/^(?:(?:mach(?:e)?|schalt(?:e)?|knips(?:e)?) )?(?:(?:das|die) )?(?:licht|lampe) (?:an|ein|aus)(?:schalten|machen)?$/.test(text)) {
    return {name: 'set_light', args: {enabled: !/ aus(?:schalten|machen)?$/.test(text)}};
  }
  if (/^(?:fist[ -]?bump|faust[ -]?check|gib (?:mir )?(?:einen? )?(?:fist[ -]?bump|faust[ -]?check|(?:die )?faust)|ghetto[ -]?faust)$/.test(text)) {
    return {name: 'fistbump', args: {}};
  }
  if (/^(?:komm(?:e)? her|komm(?:e)? zu mir)$/.test(text)) return {name:'come_here',args:{}};
  if (/^(?:lass los|lass das werkzeug los|loslassen)$/.test(text)) return {name:'release',args:{}};
  if (/^richte (?:alle|die) werkzeuge(?: auf dem tisch)? aus$/.test(text)) return {name:'align_all',args:{}};
  const pickup = /^(?:bring(?:e)?|hol(?:e)?|gib) (?:mir )?(?:(?:den|die|das|eine|einen) )?(.+)$/.exec(text);
  const tool = pickup && toolNames.get(pickup[1]);
  if (tool) return {name:'bring_tool',args:{tool}};
  return turnOrMove(text, true) ?? turnOrMove(text, false);
}
