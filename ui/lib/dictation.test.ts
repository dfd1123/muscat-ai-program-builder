// node --experimental-strip-types ui/lib/dictation.test.ts
import assert from "node:assert/strict";
import { foldResults, type Result } from "./dictation.ts";

const first = (alts: string[]) => alts[0];
const interim = (t: string): Result => ({ alts: [t], isFinal: false });
const final = (t: string): Result => ({ alts: [t], isFinal: true });

// desktop Chrome: one entry per phrase
{
  const f = foldResults([final("손 들어 "), interim("그리고 흔들어")], 1, first);
  assert.equal(f.text + f.interim, "손 들어 그리고 흔들어");
  assert.equal(f.phraseEnded, false);
}

// Android / WKWebView (IMG_5959): every entry repeats the whole utterance, respaced and growing
{
  const heard = ["좀 더 맛깔나게 했으면 좋겠고 오른쪽이 손 흔드는게", "좀 더 맛깔나게 했으면 좋겠고 오른쪽이 손 흔드는 게", "좀 더 맛깔나게 했으면 좋겠고 오른쪽이 손 흔드는 게 부", "좀 더 맛깔나게 했으면 좋겠고 오른쪽이 손 흔드는게 부담스러워"];
  const f = foldResults(heard.map(interim), 0, first, true);
  assert.equal(f.text + f.interim, heard[heard.length - 1]);
  const g = foldResults([...heard.slice(0, 3).map(interim), final(heard[3])], 0, first, true);
  assert.equal(g.text, heard[3]);
  assert.equal(g.interim, "");
  assert.equal(g.phraseEnded, true);
}

// cumulative platform, earlier words revised between interims ("손흥" -> "손은"): the latest entry wins
{
  const f = foldResults(["손흥", "손은", "손은 드는게 좀 부자연스러워"].map(interim), 0, first, true);
  assert.equal(f.text + f.interim, "손은 드는게 좀 부자연스러워");
}

// cumulative platform, a final then the next phrase's interims repeating only that phrase
{
  const f = foldResults([final("손 들어"), interim("그리고"), interim("그리고 흔들어")], 1, first, true);
  assert.equal(f.text + " " + f.interim, "손 들어 그리고 흔들어");
}

// no platform hint, but the second entry extends the first: switches to cumulative on its own
{
  const f = foldResults([interim("손 들어"), interim("손 들어 그리고"), interim("손들어 그리고 흔들어")].map((r) => r), 0, first);
  assert.equal(f.interim, "손들어 그리고 흔들어");
}

// cumulative platform, noise makes the recogniser revise earlier words in a final: it replaces, not appends
{
  const f = foldResults([final("손 들어"), interim("손 들어 그리고"), final("손 드러 그리고 흔들어")], 0, first, true);
  assert.equal(f.text, "손 드러 그리고 흔들어");
}

// cumulative platform, a short next phrase is still a new phrase
{
  const f = foldResults([final("네"), final("아니")], 0, first, true);
  assert.equal(f.text, "네아니");
  const g = foldResults([final("손 들어"), final("내려")], 0, first, true);
  assert.equal(g.text, "손 들어내려");
}

console.log("dictation ok");
