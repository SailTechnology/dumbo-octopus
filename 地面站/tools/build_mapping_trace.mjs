// Minimal replay: time, five PWM values, four independently reconstructed angles.
import {readFileSync, writeFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {parseLog} from '../web/fin-mapping.js';

const source = new URL('../../docs/experiments/pool-20261215/forward60-reverse-recovery/ac276ed30abc-2252584166-1/board-log.jsonl', import.meta.url);
const bytes = readFileSync(source);
const hash = createHash('sha256').update(bytes).digest('hex');
if (hash !== 'b77fb873ea8700a3e1e41c5586c6acca398c6c9d45b4ef061f380649d7baaeef') throw Error('Source log changed');
const frames = parseLog(bytes.toString('utf8'));
const trace = frames.map(f => [f.time - frames[0].time, f.pulses, f.reference.map(x => +x.toFixed(6))]);
writeFileSync(new URL('../web/r66-forward.json', import.meta.url), JSON.stringify({hash, trace}) + '\n');
