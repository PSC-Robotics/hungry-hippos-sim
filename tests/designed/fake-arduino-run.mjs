// Stands in for the real arduino-run.mjs in the tests: the same lines in and out, but a made-up sketch.
// It drives a motor until something is near, turns a stepper and a servo, answers "ping" and prints.
import { readFileSync } from "node:fs";
import { createInterface } from "node:readline";

const [hex, partsFile] = process.argv.slice(2), parts = JSON.parse(readFileSync(partsFile, "utf8"));
if (!readFileSync(hex, "utf8").startsWith(":")) throw new Error("That isn't Intel HEX");
let time = 0, said = 0, heard = "";
for await (const line of createInterface({ input: process.stdin })) {
  const { dt, in: input, serial = "" } = JSON.parse(line), out = {}, pins = Array(20).fill(0);
  let text = time ? "" : "Sketch started\r\n";
  time += dt; heard += serial;
  const of = (type) => parts.filter((p) => p.type === type), go = of("sonar").every((p) => input[p.id] === null || input[p.id] > 3700);
  for (const p of of("servo")) out[p.id] = time < 1 ? null : 2000;
  for (const p of of("dc")) { out[p.id] = go ? 0.6 : 0; if (go) pins[p.pins[0]] = 0.6; }
  for (const p of of("step")) out[p.id] = time < 2.01 ? 5 : 0;
  for (const p of of("step4")) out[p.id] = time < 1 ? -1 : 0;
  if (heard.includes("ping\n")) { text += "pong\r\n"; heard = ""; }
  if (heard.includes("flood\n")) { text += "line\n".repeat(200); heard = ""; }
  if (heard.includes("crash\n")) throw new Error("the sketch used too much memory");
  if (time > said) { said += 1; text += `t=${Math.round(time)} ${Object.entries(input).map(([k, v]) => `${k}:${typeof v === "number" ? v.toFixed(1) : v}`).join(" ")}\n`; }
  process.stdout.write(JSON.stringify({ parts: out, serial: text, led: 0, pins }) + "\n");
}
