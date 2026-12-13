// "Are these the same object?" (doc/OBJECT_PLACING_PLAN.md, step 4a, question 3): two
// objects' zoomed pictures (crop.ts), their labels, sizes and how far apart code placed
// them go to the model with same_prompt.md; it answers by calling decide: same or not, the
// label it sees for each, its reasons and a note. A wrong call goes back with what to fix,
// a turn without one gets a reminder (at most 3 each, as session.ts), then it fails.
// Thinking off, temperature 0 (model.ts). The answer is stored (db.ts saveAnswer) and never
// asked again on read.
import { readFileSync } from "node:fs";
import { LABELS, type Label } from "./labels.ts";
import type { Chat, ChatMessage } from "./model.ts";
import type { SameAnswer, SameQuestion } from "./link.ts";
import type { Turn } from "./session.ts";

export const SAME_PROMPT_VERSION = 1;
const SYSTEM = readFileSync(new URL("./same_prompt.md", import.meta.url), "utf8");
const REASONS = ["same_shape", "same_parts", "same_size", "same_place", "different_shape", "different_parts", "different_size",
                 "different_place", "only_a_part", "unsure"] as const;
const MAX_CORRECTIONS = 3, MAX_REMINDERS = 3;
// The labels the model may say: those code places as objects (link.ts leaves out what moves and doors).
const PLACED: readonly Label[] = LABELS.filter(l => !["person", "animal", "door", "doorway"].includes(l));
const TOOLS = [{ type: "function", function: {
  name: "decide", description: "Says whether FIRST and SECOND are the same real object, and what each is.",
  parameters: { type: "object", required: ["same", "first_label", "second_label", "reasons"], properties: {
    same: { type: "boolean", description: "true: one real object seen twice; false: two objects" },
    first_label: { type: "string", enum: PLACED, description: "What FIRST is, from its pictures" },
    second_label: { type: "string", enum: PLACED, description: "What SECOND is, from its pictures" },
    reasons: { type: "array", items: { type: "string", enum: REASONS } },
    note: { type: "string", description: "Anything else worth saying, short" },
  } } } }];
const REMINDER = "Call decide now. Don't answer in text.";

export type SameResult =
  | { result: "ok"; answer: SameAnswer; reasons: string[]; note: string | null; turns: number; transcript: Turn[] }
  | { result: "failed"; why: string; turns: number; transcript: Turn[] };

// pictures: each side's views' crops, in the question's order.
export async function askSame(chat: Chat, q: SameQuestion, pictures: [Buffer[], Buffer[]]): Promise<SameResult> {
  const cm = (m: number) => Math.round(m * 100), names = ["FIRST", "SECOND"];
  const parts: Exclude<ChatMessage["content"], string> = [];
  q.sides.forEach((side, i) => {
    parts.push({ type: "text", text: `${names[i]}: called ${side.label}, ${cm(side.width)} × ${cm(side.depth)} cm on the map, ` +
                                     `seen ${side.views.map(v => `${cm(v.d)} cm`).join(" and ")} from the camera.` });
    for (const png of pictures[i]) parts.push({ type: "image_url", image_url: { url: `data:image/png;base64,${png.toString("base64")}` } });
  });
  parts.push({ type: "text", text: `They were placed ${cm(q.apart)} cm apart. Are they the same object? Answer with decide.` });
  const messages: ChatMessage[] = [{ role: "system", content: SYSTEM }, { role: "user", content: parts }];
  const transcript: Turn[] = [{ role: "system", text: SYSTEM },
                              { role: "user", text: parts.map(p => (p.type === "text" ? p.text : "[a picture]")).join("\n") }];
  const say = (m: ChatMessage) => { messages.push(m); transcript.push({ role: m.role, text: typeof m.content === "string" ? m.content : "", ...(m.tool_calls ? { tool_calls: m.tool_calls } : {}) }); };
  let corrections = 0, reminders = 0, turns = 0;
  for (;;) {
    const reply = await chat(messages, TOOLS, { thinking: false, reasoningBudget: null });
    turns++;
    say(reply.message);
    const call = reply.message.tool_calls?.[0];
    if (!call) {
      if (++reminders > MAX_REMINDERS) return { result: "failed", why: `no decide call after ${MAX_REMINDERS} reminders`, turns, transcript };
      say({ role: "user", content: REMINDER });
      continue;
    }
    const checked = checkDecide(call.function.name, call.function.arguments);
    say({ role: "tool", tool_call_id: call.id, content: checked.ok ? "Accepted." : `Not accepted. Fix these and call decide again:\n${checked.errors.join("\n")}` });
    if (checked.ok) return { result: "ok", ...checked.value, turns, transcript };
    if (++corrections > MAX_CORRECTIONS) return { result: "failed", why: `decide was still wrong after ${MAX_CORRECTIONS} corrections`, turns, transcript };
  }
}

type Checked = { ok: true; value: { answer: SameAnswer; reasons: string[]; note: string | null } } | { ok: false; errors: string[] };
export function checkDecide(name: string, json: string): Checked {
  if (name !== "decide") return { ok: false, errors: [`there is no tool ${name}: use decide`] };
  let a: Record<string, unknown>;
  try { a = JSON.parse(json) as Record<string, unknown>; } catch { return { ok: false, errors: ["the arguments aren't JSON"] }; }
  const errors: string[] = [], label = (k: string) => {
    if (!PLACED.includes(a[k] as Label)) errors.push(`${k} must be one of: ${PLACED.join(", ")}`);
    return a[k] as Label;
  };
  if (typeof a.same !== "boolean") errors.push("same must be true or false");
  const first = label("first_label"), second = label("second_label");
  const reasons = Array.isArray(a.reasons) ? a.reasons : [];
  if (!Array.isArray(a.reasons) || reasons.some(r => !(REASONS as readonly unknown[]).includes(r))) errors.push(`reasons must be a list of: ${REASONS.join(", ")}`);
  if (errors.length) return { ok: false, errors };
  return { ok: true, value: { answer: { same: a.same as boolean, labels: [first, second] }, reasons: reasons as string[],
                              note: typeof a.note === "string" && a.note ? a.note : null } };
}
