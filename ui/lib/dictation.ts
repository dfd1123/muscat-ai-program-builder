export type Result = { alts: string[]; isFinal: boolean };

const strip = (s: string) => s.replace(/\s/g, "");
/** `whole` minus the leading part that spells `head` (whitespace aside); `whole` itself when it does not start with `head`. */
const afterHead = (whole: string, head: string) => {
  const want = strip(head);
  if (!want) return whole;
  if (!strip(whole).startsWith(want)) return null;
  let seen = 0;
  for (let i = 0; i < whole.length; i++) {
    if (!/\s/.test(whole[i])) seen++;
    if (seen === want.length) return whole.slice(i + 1);
  }
  return "";
};

const distance = (a: string, b: string) => {
  let prev = Array.from({ length: b.length + 1 }, (_, j) => j);
  for (let i = 1; i <= a.length; i++) {
    const row = [i];
    for (let j = 1; j <= b.length; j++) row[j] = Math.min(prev[j] + 1, row[j - 1] + 1, prev[j - 1] + (a[i - 1] === b[j - 1] ? 0 : 1));
    prev = row;
  }
  return prev[b.length];
};
const revises = (next: string, heard: string) => {
  const h = strip(heard);
  const n = strip(next).slice(0, h.length);
  return h.length >= 2 && distance(n, h) <= Math.max(1, Math.floor(h.length * 0.4));
};

/** One recogniser session's words, rebuilt from its whole result list each event.
 * Desktop Chrome lists each phrase once. Safari, WKWebView and Android (the OS recogniser) repeat everything heard so far
 * in every entry, respacing and revising earlier words as they go — so there the latest entry is the whole session:
 * `cumulative` says so up front (by platform); an entry that begins with all the text before it also switches it on. */
export const foldResults = (results: Result[], resultIndex: number, pick: (alts: string[]) => string, cumulative = false) => {
  let text = "";
  let interim = "";
  let segments: string[][] = [];
  let phraseEnded = false;
  results.forEach((r, i) => {
    const best = r.isFinal ? pick(r.alts) : (r.alts[0] ?? "");
    const rest = afterHead(best, text + interim);
    const extendsAll = rest !== null && strip(text + interim).length > 0;
    // noise makes the recogniser revise earlier words in a final
    const revised = cumulative && r.isFinal && !extendsAll && revises(best, text + interim);
    if (extendsAll) cumulative = true;
    if (r.isFinal) {
      if (extendsAll || revised) {
        text = best;
        segments = [];
      } else text += best;
      segments.push([best, ...r.alts.filter((t) => t !== best)]);
      interim = "";
      if (i >= resultIndex) phraseEnded = true;
    } else if (cumulative) {
      interim = afterHead(best, text) ?? best; // the latest interim is all of this phrase so far
    } else interim += best;
  });
  return { text, interim, segments, phraseEnded };
};
