// How many prompt tokens one picture costs at each enlargement (README.md, "Picture size").
// node vlm_lab/tokens.ts <snapshot> [scales...]   default scales 1 4 4.8 6

import { chat, img, snapshot, enlarged } from "./lab.ts";
const [n, ...ks] = process.argv.slice(2).map(Number), { picture } = await snapshot(n);
const textOnly = (await chat([{ role: "user", content: [{ type: "text", text: "Say ok." }] }], [], { max_tokens: 2 })).usage.prompt_tokens;
for (const k of ks.length ? ks : [1, 4, 4.8, 6]) {
  const r = await chat([{ role: "user", content: [img(enlarged(picture, k)), { type: "text", text: "Say ok." }] }], [], { max_tokens: 2 });
  console.log(`${k}x (${Math.round(160 * k)} x ${Math.round(120 * k)}): ${r.usage.prompt_tokens - textOnly} image tokens`);
}
