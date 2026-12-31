import { memo, useEffect, useRef, useState, type ComponentType } from "react";
import { createPortal } from "react-dom";
import { foldResults } from "./lib/dictation";
import { RBIconButton, RBIcons, RBLabelButton, RBSpinner, RBTextArea } from "@rainbow-robotics/plugin-ui/react";
import { useRb } from "@rainbow-robotics/plugin-ui/sdk";
import { type Strings, strings } from "./lib/i18n";

import pluginIcon from "../assets/icon.svg?inline";

import {
  type BackendState,
  type Conversation,
  type Draft,
  type Msg,
  byRecent,
  newConversation,
  useConversations,
} from "./lib/conversations";
type PublicConfig = {
  has_api_key: boolean;
  /** component → be_service ("manipulate", "amr" …) */
  robot_kinds?: Record<string, string>;
  robot_aliases?: Record<string, string>;
  robot_model?: string;
  anthropic_base_url: string;
  model: string;
  muscat_base_url: string;
  has_muscat_token: boolean;
  thinking: string;
  ui_chunks?: string[];
};
// the file this UI was loaded from: after a reinstall the backend ships different ones, and this page still runs the old
const MY_CHUNK = (() => {
  try {
    return new URL(import.meta.url).pathname.split("/").pop() ?? "";
  } catch {
    return "";
  }
})();
type Scope = { point?: string; taskId?: string; robotModel?: string };
type HostProgram = {
  setSteps: (steps: unknown[], scope?: Scope) => Promise<void>;
  getSteps?: (scope?: Scope) => Promise<unknown[]>;
  getCatalog?: (scope?: Scope) => Promise<unknown[]>;
  getCommandDefaults?: (command: string, scope?: Scope) => Promise<unknown>;
};

const MODELS = ["claude-opus-5-5", "claude-sonnet-5-5", "claude-haiku-5-5"];
// Example prompts by robot kind (be_service). Until the backend says what the robot is, only commands every robot has.
type SuggestionKey = keyof Strings["suggestions"];
type Suggestion = { label: string; text: string; Icon: typeof RBIcons.SvgFlowArrow };
const SUGGESTIONS: Record<"common" | "manipulate" | "amr", [SuggestionKey, Suggestion["Icon"]][]> = {
  common: [
    ["waitLog", RBIcons.SvgClock],
    ["varLoop", RBIcons.SvgArrowCounterClockwiseBold],
    ["subroutine", RBIcons.SvgFlowArrow],
  ],
  manipulate: [
    ["shuttle", RBIcons.SvgArrowsLeftRightBold],
    ["homeWait", RBIcons.SvgRobotArmBold],
    ["subroutine", RBIcons.SvgFlowArrow],
  ],
  amr: [
    ["goal", RBIcons.SvgMapPinBold],
    ["patrol", RBIcons.SvgArrowsLeftRightBold],
    ["dock", RBIcons.SvgChargingBold],
  ],
};
const worded = (t: Strings, list: [SuggestionKey, Suggestion["Icon"]][]): Suggestion[] =>
  list.map(([key, Icon]) => ({ ...t.suggestions[key], Icon }));

const suggestionsFor = (t: Strings, kinds: string[]) => {
  const known = kinds.filter((k): k is "manipulate" | "amr" => k === "manipulate" || k === "amr");
  if (known.length === 0) return worded(t, SUGGESTIONS.common);
  if (new Set(known).size === 1) return worded(t, SUGGESTIONS[known[0]]);
  return worded(t, [SUGGESTIONS.manipulate[0], SUGGESTIONS.amr[0], SUGGESTIONS.common[2]]); // arm + base on one robot
};

// a multi-component robot: examples that coordinate its components, named as the Program page names them
const multiSuggestions = (t: Strings, kinds: Record<string, string>, aliases: Record<string, string>) => {
  const name = (c: string) => aliases[c] || c;
  const arms = Object.keys(kinds).filter((c) => kinds[c] === "manipulate");
  const amr = Object.keys(kinds).find((c) => kinds[c] === "amr");
  const out: Suggestion[] = [];
  if (arms.length >= 2) {
    out.push({ label: t.inOrder.label, text: t.inOrder.text(name(arms[0]), name(arms[1])), Icon: RBIcons.SvgFlowArrow });
    out.push({ label: t.together.label, text: t.together.text(arms.slice(0, 3).map(name).join(", ")), Icon: RBIcons.SvgRobotArmBold });
  }
  if (amr && arms.length) {
    out.push({ label: t.thenWork.label, text: t.thenWork.text(name(amr), name(arms[0])), Icon: RBIcons.SvgMapPinBold });
  }
  return out.length ? out : worded(t, SUGGESTIONS.common);
};

type Dictation = { base: string; final: string; segments: string[][]; session: string; sessionSegments: string[][]; interim: string };
const emptyDictation = (): Dictation => ({ base: "", final: "", segments: [], session: "", sessionSegments: [], interim: "" });

type Meter = { ctx: AudioContext; stream: MediaStream; analyser: AnalyserNode; data: Uint8Array<ArrayBuffer> };

// On Android and iOS the recogniser is the OS's own service with its own microphone line, and Android silences that line
// while the page holds one (dumpsys audio: "VOICE_RECOGNITION silenced"). Desktop browsers listen in-process and share.
const NATIVE_SPEECH = /Android|iPhone|iPad/i.test(navigator.userAgent) || (navigator.maxTouchPoints > 1 && /Mac/.test(navigator.userAgent));

/** Opens a second line to the microphone only to measure how loud the room is; the recogniser keeps its own. Fails quietly. */
const openMeter = async (): Promise<Meter | null> => {
  if (NATIVE_SPEECH) return null;
  try {
    const stream = await navigator.mediaDevices.getUserMedia({ audio: true });
    const ctx = new AudioContext();
    const analyser = ctx.createAnalyser();
    analyser.fftSize = 512;
    analyser.smoothingTimeConstant = 0.6;
    ctx.createMediaStreamSource(stream).connect(analyser);
    return { ctx, stream, analyser, data: new Uint8Array(analyser.fftSize) };
  } catch {
    return null;
  }
};
const closeMeter = (m: Meter | null) => {
  m?.stream.getTracks().forEach((t) => t.stop());
  void m?.ctx.close().catch(() => undefined);
};

/** The whole screen dims while the operator holds the mic: a ring that swells with their voice and the words as they are heard. */
const ListenOverlay = ({ text, held, meter, sound }: { text: string; held: boolean; meter: React.RefObject<Meter | null>; sound: React.RefObject<boolean> }) => {
  const t = strings(useRb().language);
  const ringRef = useRef<HTMLDivElement>(null);
  useEffect(() => {
    let raf = 0;
    const tick = () => {
      const m = meter.current;
      if (m && ringRef.current) {
        m.analyser.getByteTimeDomainData(m.data);
        let sum = 0;
        for (let i = 0; i < m.data.length; i++) {
          const v = (m.data[i] - 128) / 128;
          sum += v * v;
        }
        const level = Math.min(1, Math.sqrt(sum / m.data.length) * 6);
        ringRef.current.style.setProperty("--lvl", level.toFixed(3));
      } else if (ringRef.current) {
        // no meter: the recogniser's own sound-start/end events drive a steady breathing while a voice is heard
        const level = sound.current ? 0.45 + 0.25 * Math.sin(performance.now() / 160) : 0;
        ringRef.current.style.setProperty("--lvl", level.toFixed(3));
      }
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, [meter, sound]);
  return createPortal(
    <div className="pointer-events-none fixed inset-0 z-[9999] flex flex-col items-center justify-center gap-8 bg-black/70 px-8 text-center backdrop-blur-sm" style={{ animation: "ai-listen-in 220ms ease-out" }}>
      <style>{`@keyframes ai-listen-in{from{opacity:0}to{opacity:1}}@keyframes ai-listen-wave{0%{transform:scale(1);opacity:.5}100%{transform:scale(2.4);opacity:0}}`}</style>
      <div ref={ringRef} className="relative flex size-32 items-center justify-center" style={{ ["--lvl" as string]: 0 }}>
        {[0, 1, 2].map((i) => (
          <span key={i} className="absolute inset-0 rounded-full border-2 border-fg-brand" style={{ animation: `ai-listen-wave 2.1s ${i * 0.7}s ease-out infinite` }} />
        ))}
        <span className="absolute inset-0 rounded-full bg-fg-brand/30 transition-transform duration-75" style={{ transform: "scale(calc(1 + var(--lvl) * 0.9))" }} />
        <span className="relative flex size-20 items-center justify-center rounded-full bg-fg-brand text-fg-static-white shadow-2xl transition-transform duration-75" style={{ transform: "scale(calc(1 + var(--lvl) * 0.25))" }}>
          <MicIcon className="size-9" />
        </span>
      </div>
      <p className="max-w-[48rem] text-balance text-[2rem] leading-snug font-semibold text-fg-static-white" style={{ minHeight: "2.5rem" }}>
        {text.trim() || <span className="opacity-50">{t.listening}</span>}
      </p>
      <p className="text-fg-static-white opacity-70 typo-body-md-normal">{held ? t.releaseWhenDone : t.settling}</p>
    </div>,
    document.body,
  );
};

const Kbd = ({ children }: { children: string }) => (
  <span className="rounded-sm bg-fill-subtlest px-1.5 py-0.5 font-mono typo-body-2xs-normal text-fg-subtle">
    {children}
  </span>
);

type Status = { step: string; n?: number; of?: number };
type StepRow = Status & { at: number };
// what the backend says the turn is doing (chat/status) → a line in the waiting bubble
const STEP_ICONS: Record<string, ComponentType<{ className?: string }>> = {
  think: RBIcons.SvgWand,
  next: RBIcons.SvgWand,
  retry: RBIcons.SvgArrowCounterClockwiseBold,
  lookup: RBIcons.SvgSearchBold,
  aim: RBIcons.SvgPathBold,
  plan: RBIcons.SvgRobotArmBold,
  pose: RBIcons.SvgRobotArmBold,
  write: RBIcons.SvgNotePencilBold,
  check: RBIcons.SvgListChecksBold,
  fix: RBIcons.SvgArrowCounterClockwiseBold,
  explain: RBIcons.SvgPencilSimpleBold,
  answer: RBIcons.SvgPencilSimpleBold,
};
// Voice input: the browser's own recogniser (Chrome sends the audio to Google). It needs a secure page
// (https or localhost) and the microphone permission; elsewhere the button is not shown.
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const Recognizer: any = typeof window !== "undefined" ? (window as any).SpeechRecognition ?? (window as any).webkitSpeechRecognition : undefined;
// not in Electron: its Chromium has the API but no speech service behind it
const canListen = !!Recognizer && typeof window !== "undefined" && window.isSecureContext && !/Electron/i.test(navigator.userAgent);
// plugin-ui has no microphone icon (SvgRecording is three dots)
const MicIcon = ({ className }: { className?: string }) => (
  <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth={2} strokeLinecap="round" strokeLinejoin="round" className={className} aria-hidden="true">
    <rect x="9" y="3" width="6" height="11" rx="3" />
    <path d="M5 11a7 7 0 0 0 14 0" />
    <path d="M12 18v3" />
  </svg>
);

function Progress({ steps, since }: { steps: StepRow[]; since: number }) {
  const t = strings(useRb().language);
  const [now, setNow] = useState(Date.now());
  useEffect(() => {
    const id = setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(id);
  }, []);
  const done = steps.slice(0, -1).slice(-3);
  const cur = steps[steps.length - 1];
  const info = cur ? t.steps[cur.step] : undefined;
  const Icon = (cur && STEP_ICONS[cur.step]) || RBIcons.SvgWand;
  const elapsed = now - since;
  const seconds = Math.floor(elapsed / 1000);
  return (
    <div className="flex min-w-[14rem] flex-col gap-1.5 rounded-2xl rounded-tl-sm bg-bg-raised px-3 py-2.5">
      {done.map((s, i) => (
        <div key={`${s.step}-${s.at}-${i}`} className="flex items-center gap-2 typo-body-2xs-normal text-fg-subtlest">
          <RBIcons.SvgCheckCircle className="size-3.5 shrink-0" />
          <span className="truncate">{t.steps[s.step]?.done}</span>
        </div>
      ))}
      <div className="flex items-center gap-2 typo-body-xs-medium text-fg-default">
        <Icon className="size-4 shrink-0 text-fg-brand" />
        <span className="truncate">
          {info?.label ?? t.preparing}
          {cur?.of && cur.of > 1 ? ` (${cur.n}/${cur.of})` : cur?.step === "next" ? ` (${t.nth(cur.n ?? 1)})` : cur?.step === "retry" ? ` (${t.poses(cur.n ?? 1)})` : ""}
        </span>
        <RBSpinner size={12} className="ml-auto shrink-0" />
      </div>
      <div className="flex items-center gap-2 typo-body-2xs-normal text-fg-subtlest">
        <span className="shrink-0 font-mono">{t.elapsed(Math.floor(seconds / 60), seconds % 60)}</span>
        {elapsed > 6000 && <span className="truncate">{t.tip} · {t.hints[Math.floor(elapsed / 9000) % t.hints.length]}</span>}
      </div>
    </div>
  );
}

const formatTime = (at: number, locale: string) =>
  new Date(at).toLocaleTimeString(locale, {
    hour: "numeric",
    minute: "2-digit",
  });

const REPLY_TIMEOUT_MS = 3 * 60 * 1000;
const fromTranscript = (t: BackendState["transcript"]): Msg[] =>
  (t ?? []).map((m) => ({
    role: m.role === "user" ? "user" : "assistant",
    text: m.text,
    at: m.at,
    askPose: m.ask_pose,
    error: m.error,
  }));
const formatDay = (at: number, locale: string) =>
  new Date(at).toLocaleDateString(locale, {
    month: "numeric",
    day: "numeric",
  });

// ponytail: "virtual scroll" = content-visibility:auto (browser skips layout/paint offscreen)
// + memo (streaming re-renders only the live row). Swap for @tanstack/react-virtual if it still lags.
const ROW = "-mx-1.5 px-1.5 [content-visibility:auto] [contain-intrinsic-size:auto_2.5rem]";

const Row = memo(function Row({ m, first, last, live }: { m: Msg; first: boolean; last: boolean; live: boolean }) {
  const { locale } = strings(useRb().language);
  const time = last && m.at ? formatTime(m.at, locale) : null;
  const text = m.text.replace(/\*\*/g, "");

  if (m.role === "user") {
    return (
      <div className={`${ROW} flex items-end justify-end gap-1.5 ${first ? "mt-2" : ""}`}>
        {time && <span className="shrink-0 typo-body-2xs-normal text-fg-subtlest">{time}</span>}
        <div
          className={`max-w-[78%] whitespace-pre-wrap break-words rounded-2xl bg-fill-brand px-3 py-2 typo-body-xs-normal text-fg-static-white ${first ? "rounded-tr-none" : ""}`}
        >
          {text}
        </div>
      </div>
    );
  }

  const bubble = m.error ? "border-1 border-border-danger bg-fill-danger-subtlest text-fg-danger" : "bg-bg-raised";
  return (
    <div className={`${ROW} flex items-start gap-2 ${first ? "mt-2" : ""}`}>
      <div className="w-8 shrink-0">
        {first && (
          <div className="flex size-8 items-center justify-center rounded-xl bg-fill-brand-subtlest text-fg-brand">
            <RBIcons.SvgWand className="size-4" />
          </div>
        )}
      </div>
      <div className="flex min-w-0 flex-1 flex-col gap-1">
        {first && <span className="typo-body-2xs-medium text-fg-subtle">AI</span>}
        <div className="flex items-end gap-1.5">
          <div
            className={`max-w-[85%] whitespace-pre-wrap break-words rounded-2xl px-3 py-2 typo-body-xs-normal ${bubble} ${first ? "rounded-tl-none" : ""}`}
          >
            {text}
            {live && <span className="ml-0.5 animate-pulse">▍</span>}
          </div>
          {time && !live && <span className="shrink-0 typo-body-2xs-normal text-fg-subtlest">{time}</span>}
        </div>
      </div>
    </div>
  );
});

/** `compact`: Program-page monitor tab — the tab bar already names the plugin, so keep the chrome to one thin row. */
export default function App({ compact = false }: { compact?: boolean } = {}) {
  const rb = useRb();
  const t = strings(rb.language);
  const tRef = useRef(t); // for handlers that outlive the render they were made in
  tRef.current = t;
  const hostProgram = (rb as unknown as { program?: HostProgram }).program;
  // In a Program-page monitor tab the host tells us which task / component the tab belongs to.
  const tabScope = (rb.data && typeof rb.data === "object" ? (rb.data as Scope) : undefined)?.taskId
    ? (rb.data as Scope)
    : undefined;
  const [cfg, setCfg] = useState<PublicConfig | null>(null);
  // A multi-component robot is edited as a whole: every component's main task goes to the AI and comes back.
  const components = Object.keys(cfg?.robot_kinds ?? {});
  const multi = components.length > 1;
  const scope = tabScope;
  const scopeRef = useRef(scope);
  scopeRef.current = scope;
  const sourcesRef = useRef<Record<string, string>>({}); // command -> catalog source (manipulate / amr / common)
  const componentsRef = useRef(components);
  componentsRef.current = components;
  const kindsRef = useRef(cfg?.robot_kinds ?? {});
  kindsRef.current = cfg?.robot_kinds ?? {};
  const { save, select, remove } = useConversations.getState();
  const saved = useConversations((s) => s.conversations);
  const robot = cfg?.robot_model ?? "";
  const robotRef = useRef(robot);
  robotRef.current = robot;
  const currentId = useConversations((s) => (robot ? s.currentIds[robot] : undefined));
  const [conv, setConv] = useState<Conversation>(newConversation);
  const convRef = useRef(conv);
  convRef.current = conv;
  const messages = conv.messages;
  const draft = conv.draft;
  const [input, setInput] = useState("");
  const [streaming, setStreaming] = useState(false);
  const [progress, setProgress] = useState<{ since: number; steps: StepRow[] }>({ since: 0, steps: [] });
  const [listening, setListening] = useState(false);
  const [held, setHeld] = useState(false); // the mic button is down (holdRef, for the overlay to show)
  const [stale, setStale] = useState(false); // a newer plugin build is installed than the one this page runs
  const recRef = useRef<{ stop: () => void; abort: () => void } | null>(null);
  // what was typed before the mic started, what it has settled so far, and every reading the recogniser offered per phrase
  // what was typed before the mic started, what earlier recogniser sessions settled, and this session's words (rebuilt each event)
  const dictationRef = useRef<Dictation>(emptyDictation());
  const forcedRef = useRef(false); // the mic was closed by us, not by the recogniser finishing a phrase
  const holdRef = useRef(false); // the mic button is held down
  const stopTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null); // the mic closes a moment after the button is let go
  const endedRef = useRef<(() => void) | null>(null); // resolves once the recogniser has delivered its last words
  const inputRef = useRef("");
  inputRef.current = input;
  const dictated = (d: Dictation) => d.base + d.final + d.session + d.interim;
  const meterRef = useRef<Meter | null>(null); // the room's loudness, for the listening overlay
  const soundRef = useRef(false); // the recogniser hears a voice right now (where no meter runs)
  const treeBeforeRef = useRef<unknown>(undefined); // the Program page as it was when the request went out, for the stop button
  const vocabRef = useRef<string[] | null>(null); // words from the robot (commands, components, programs) for picking a reading
  const [showHistory, setShowHistory] = useState(false);
  const listRef = useRef<HTMLDivElement>(null);
  const pinnedRef = useRef(true); // the list sits at the latest message unless the operator scrolled up
  const userScrollRef = useRef(false); // the scroll comes from the operator (wheel, touch, scrollbar, keys), not from rows growing
  const sendingRef = useRef(false);
  const ridRef = useRef(""); // events of other devices / earlier requests are ignored
  const appliedRef = useRef("");

  /** Update the open conversation and persist it. */
  const update = (fn: (c: Conversation) => Conversation) => {
    const next = { ...fn(convRef.current), updatedAt: Date.now() };
    next.robot ||= robotRef.current;
    convRef.current = next;
    setConv(next);
    save(next);
  };

  const applyDraft = (d: Draft, force = false) => {
    update((c) => ({ ...c, draft: d }));
    const key = JSON.stringify(d.commands);
    if (!hostProgram || (!force && key === appliedRef.current)) return;
    appliedRef.current = key;
    const tasks = d.commands.every((t) => (t as { command?: string }).command === "Task")
      ? (d.commands as { component: string; children?: unknown[] }[])
      : null;
    const apply = tasks
      ? tasks.reduce<Promise<void>>(
          (prev, t) =>
            prev.then(() =>
              hostProgram.setSteps(t.children ?? [], { robotModel: t.component }).catch((error: unknown) => {
                // a component without a main task on this page (the AMR, usually) and nothing to put there: not worth a toast
                if (t.children?.length || !(error instanceof Error && error.message.startsWith("no task for component"))) throw error;
              }),
            ),
          Promise.resolve(),
        )
      : hostProgram.setSteps(d.commands, scopeRef.current);
    apply
      .then(() => rb.toast({ type: "success", message: tRef.current.applied }))
      .catch((error: unknown) =>
        rb.toast({
          type: "warning",
          message:
            error instanceof Error && error.message === "program not loaded"
              ? tRef.current.openProgramFirst
              : error instanceof Error
                ? error.message
                : tRef.current.applyFailed,
        }),
      );
  };

  const finish = (p: { state?: BackendState }) => {
    // tell the backend a panel took this outcome: with none open, Muscat itself applies the program and shows a toast
    if (ridRef.current) rb.action("chat/seen", { rid: ridRef.current }).catch(() => undefined);
    ridRef.current = "";
    setStreaming(false);
    update((c) => ({
      ...c,
      pending: undefined,
      state: p.state ?? c.state,
      messages: p.state?.transcript ? fromTranscript(p.state.transcript) : c.messages,
    }));
  };

  /** The panel was closed while a request ran: pick up its outcome, or keep waiting for it. */
  const resume = (rid: string) => {
    ridRef.current = rid;
    setStreaming(true);
    rb.action<{ done?: boolean; draft?: Draft; state?: BackendState; started?: number; steps?: StepRow[]; hostApplied?: boolean }>("chat/result", { rid })
      .then((r) => {
        if (ridRef.current !== rid) return;
        if (r.started) setProgress({ since: r.started, steps: r.steps ?? [] }); // the clock and steps of the running request, not from zero
        // put on the Program page by Muscat while this panel was closed: not again, over what the operator did since
        if (r.draft && r.hostApplied) appliedRef.current = JSON.stringify(r.draft.commands);
        if (r.draft) applyDraft(r.draft);
        if (r.done) finish(r);
        else if (r.done === undefined) {
          finish({});
          rb.toast({ type: "warning", message: tRef.current.noReply });
        }
      })
      .catch(() => undefined);
  };

  const open = (c: Conversation) => {
    convRef.current = c;
    setConv(c);
    appliedRef.current = c.draft ? JSON.stringify(c.draft.commands) : "";
    select(c);
    if (c.pending) resume(c.pending);
  };

  // the same conversation open twice (the panel and the Program tab): follow what the other view saves, and the request it started
  const mirrored = useConversations((s) => s.conversations[conv.id]);
  useEffect(() => {
    if (!mirrored || mirrored.updatedAt <= convRef.current.updatedAt) return;
    convRef.current = mirrored;
    setConv(mirrored);
    appliedRef.current = mirrored.draft ? JSON.stringify(mirrored.draft.commands) : "";
    if (mirrored.pending && ridRef.current !== mirrored.pending) resume(mirrored.pending);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [mirrored]);

  // another robot (robot-info) has its own conversations: leave the open one when it belongs elsewhere
  const restoredRef = useRef("");
  useEffect(() => {
    if (!robot || !convRef.current.robot || convRef.current.robot === robot) return;
    restoredRef.current = "";
    open(newConversation(robot));
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [robot]);

  // the saved conversations arrive after mount: reopen this robot's last one unless a chat already started
  useEffect(() => {
    if (!robot || !currentId || restoredRef.current === robot) return;
    restoredRef.current = robot;
    useConversations.getState().expire();
    const last = useConversations.getState().conversations[currentId];
    if (last && !convRef.current.messages.length) open(last);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [robot, currentId]);

  useEffect(() => {
    if (!hostProgram?.getCatalog) return;
    // arms and an AMR base have different command sets: one catalog per kind of component, merged
    const byKind = multi
      ? Object.values(Object.fromEntries(components.map((c) => [kindsRef.current[c] ?? c, c])))
      : [scope?.robotModel];
    Promise.all(byKind.map((c) => hostProgram.getCatalog!(c ? { ...scope, robotModel: c } : scope)))
      .then((lists) => {
        const merged = new Map<string, { command: string; source?: string }>();
        for (const item of lists.flat() as { command: string; source?: string }[]) {
          if (!merged.has(item.command)) merged.set(item.command, item);
        }
        sourcesRef.current = Object.fromEntries([...merged.values()].map((i) => [i.command, i.source ?? ""]));
        return rb.action("context/set", { catalog: [...merged.values()], scope });
      })
      .catch(() => undefined);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [scope?.taskId, scope?.robotModel, components.join()]);

  // the robot behind the host can change while the panel is open (another model loaded): read it fresh
  const loadConfig = () =>
    rb.action<PublicConfig>("config/get").then((c) => {
      componentsRef.current = Object.keys(c.robot_kinds ?? {});
      kindsRef.current = c.robot_kinds ?? {};
      setCfg(c);
      if (MY_CHUNK && c.ui_chunks?.length && !c.ui_chunks.includes(MY_CHUNK)) setStale(true);
      return c;
    });

  useEffect(() => {
    // the backend may still be starting (plugin just installed or restarted): it announces `state` ready, then we ask again
    const loadConfigAndWarn = () =>
      loadConfig()
        .then((c) => {
          if (!c.has_api_key && !c.anthropic_base_url) rb.toast({ type: "warning", message: tRef.current.noKey });
        })
        .catch(() => undefined); // the header shows "connecting" until it answers
    loadConfigAndWarn();

    const mine = (p: { rid?: string }) => !!p.rid && p.rid === ridRef.current;
    const subs = [
      rb.sub<{ rid?: string; text: string }>("chat/delta", (p) => {
        if (!mine(p)) return;
        setConv((c) => {
          const last = c.messages[c.messages.length - 1];
          const msgs: Msg[] =
            last?.role === "assistant" && !last.error
              ? [...c.messages.slice(0, -1), { ...last, text: last.text + p.text }]
              : [...c.messages, { role: "assistant", text: p.text, at: Date.now() }];
          return (convRef.current = { ...c, messages: msgs });
        });
      }),
      rb.sub<Status & { rid?: string }>("chat/status", (p) => {
        if (!mine(p)) return;
        setProgress((g) => {
          const last = g.steps[g.steps.length - 1];
          const row = { step: p.step, n: p.n, of: p.of, at: Date.now() };
          const steps = last?.step === p.step ? [...g.steps.slice(0, -1), row] : [...g.steps, row];
          return { since: g.since || row.at, steps };
        });
      }),
      rb.sub<{ rid?: string; state?: BackendState }>("chat/done", (p) => mine(p) && finish(p)),
      rb.sub<{ rid?: string; state?: BackendState }>("chat/error", (p) => mine(p) && finish(p)),
      rb.sub<Draft & { rid?: string }>("program/draft", (p) => mine(p) && applyDraft(p)),
      rb.sub<{ ready?: boolean }>("state", (p) => p.ready && loadConfigAndWarn()),
      // defaults that read the live robot are built by the host only when the AI is about to use the command
      rb.sub<{ rid?: string; commands: string[] }>("catalog/need", async (p) => {
        if (!mine(p)) return;
        const pairs = await Promise.all(
          p.commands.map(async (c) => [c, await hostProgram?.getCommandDefaults?.(c, scopeFor(c)).catch(() => null)]),
        );
        rb.action("catalog/defaults", { rid: p.rid, defaults: Object.fromEntries(pairs.filter(([, d]) => d)) });
      }),
    ];
    return () => {
      subs.forEach((p) => p.then((s) => s.undeclare()));
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  useEffect(() => {
    const el = listRef.current;
    if (!el) return;
    // stay on the latest message while the list changes — new rows, the typing dots, a reply growing as it streams,
    // the list showing again after a hidden tab or the history view — unless the operator scrolled up
    const stick = () => {
      if (!pinnedRef.current) return;
      userScrollRef.current = false;
      el.scrollTop = el.scrollHeight;
    };
    // rows too: content-visibility rows change height when laid out, with no mutation and no change to the list's own size
    const ro = new ResizeObserver(stick);
    const watch = () => {
      ro.observe(el);
      for (const row of el.children) ro.observe(row);
      stick();
    };
    watch();
    const mo = new MutationObserver(watch);
    mo.observe(el, { childList: true, subtree: true, characterData: true });
    return () => {
      ro.disconnect();
      mo.disconnect();
    };
  }, []);

  useEffect(() => {
    // a reply that never arrives (backend restarted mid-turn) must not lock the input for good
    if (!streaming) return;
    const id = setTimeout(() => {
      ridRef.current = "";
      setStreaming(false);
      rb.toast({
        type: "warning",
        message: tRef.current.replyTimeout,
      });
    }, REPLY_TIMEOUT_MS);
    return () => clearTimeout(id);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [streaming]);

  // the component whose command set has this command (an AMR command needs an AMR component)
  const scopeFor = (command: string): Scope | undefined => {
    const source = sourcesRef.current[command];
    const match = componentsRef.current.find((c) => kindsRef.current[c] === source);
    return match ? { robotModel: match } : scopeRef.current;
  };

  const currentSteps = async (comps: string[]) =>
    comps.length > 1
      ? Object.fromEntries(
          await Promise.all(
            comps.map(async (c) => [c, (await hostProgram?.getSteps?.({ robotModel: c }).catch(() => [])) ?? []]),
          ),
        )
      : await hostProgram?.getSteps?.(scope).catch(() => undefined);

  const closeMic = () => {
    const rec = recRef.current;
    recRef.current = null;
    setListening(false);
    soundRef.current = false;
    closeMeter(meterRef.current);
    meterRef.current = null;
    rec?.stop();
  };

  /** The button was let go. The recogniser finishes the phrase itself a moment after the voice stops (that final reading has
   * the last syllable); it is sent then. Only if no phrase end comes within 2 s is the mic closed by force. */
  const finishDictation = () => {
    if (stopTimerRef.current) clearTimeout(stopTimerRef.current);
    stopTimerRef.current = null;
    void settleDictation().then(() => {
      if (inputRef.current.trim()) void send(inputRef.current);
    });
  };
  const stopListening = () => {
    holdRef.current = false;
    setHeld(false);
    if (!recRef.current || stopTimerRef.current) return;
    stopTimerRef.current = setTimeout(() => {
      stopTimerRef.current = null;
      forcedRef.current = true;
      finishDictation();
    }, 2000);
  };

  /** Everything said so far is in the input: the mic is closed now and the recogniser's last words waited for (briefly). */
  // (declared after stopListening/finishDictation; both only run on events, by which time it exists)
  const settleDictation = () =>
    new Promise<void>((resolve) => {
      if (stopTimerRef.current) clearTimeout(stopTimerRef.current);
      stopTimerRef.current = null;
      if (!recRef.current) return resolve();
      const timer = setTimeout(resolve, 1200);
      endedRef.current = () => {
        clearTimeout(timer);
        resolve();
      };
      closeMic();
    });

  // the reading that names the most of what this robot calls things wins; otherwise the recogniser's own first choice
  const pickReading = (alts: string[]) => {
    const vocab = vocabRef.current ?? [];
    const score = (t: string) => {
      const flat = t.replace(/\s/g, "").toLowerCase();
      return vocab.reduce((n, w) => (flat.includes(w.replace(/\s/g, "").toLowerCase()) ? n + w.length : n), 0);
    };
    return alts.reduce((best, t) => (score(t) > score(best) ? t : best), alts[0]);
  };

  const dropMic = () => {
    if (stopTimerRef.current) clearTimeout(stopTimerRef.current);
    stopTimerRef.current = null;
    endedRef.current = null;
    dictationRef.current = emptyDictation();
    const old = recRef.current;
    recRef.current = null;
    closeMeter(meterRef.current);
    meterRef.current = null;
    old?.abort();
  };

  const startListening = async () => {
    if (!canListen) return;
    dropMic();
    if (!vocabRef.current) rb.action<string[]>("chat/vocabulary").then((w) => (vocabRef.current = Array.isArray(w) ? w : [])).catch(() => undefined);
    // the browser asks for the microphone on first use; asked here, the answer comes before the recogniser starts
    try {
      const perm = await navigator.permissions?.query({ name: "microphone" as PermissionName }).catch(() => null);
      if (perm?.state !== "granted") {
        const stream = await navigator.mediaDevices.getUserMedia({ audio: true });
        stream.getTracks().forEach((t) => t.stop());
      }
    } catch (e) {
      const name = e instanceof Error ? e.name : "";
      rb.toast({ type: "warning", message: name === "NotAllowedError" ? tRef.current.micErrors["not-allowed"] : tRef.current.micOpenFailed(name) });
      return;
    }
    if (recRef.current || !holdRef.current) {
      if (!recRef.current) setListening(false); // the button was let go while the browser asked; nothing listens now
      return;
    }
    const rec = new Recognizer();
    setInput(""); // a new press starts over
    rec.lang = tRef.current.locale;
    rec.continuous = true;
    rec.interimResults = true;
    rec.maxAlternatives = 5;
    // an aborted recogniser can still deliver late results
    const d = emptyDictation();
    dictationRef.current = d;
    forcedRef.current = false;
    rec.onresult = (e: { resultIndex: number; results: ArrayLike<ArrayLike<{ transcript: string }> & { isFinal: boolean }> }) => {
      const heard = (d.session + d.interim).trim();
      const f = foldResults(
        Array.from(e.results, (r) => ({ alts: Array.from(r, (a) => a.transcript), isFinal: r.isFinal })),
        e.resultIndex,
        pickReading,
        NATIVE_SPEECH, // the OS recogniser repeats the whole utterance in every entry
      );
      // a mic closed by force cuts the phrase: the last words it had heard (the interim text) are the fuller reading
      if (forcedRef.current && f.phraseEnded && heard.length > f.text.trim().length && heard.startsWith(f.text.trim())) f.text = heard;
      d.session = f.text;
      d.sessionSegments = f.segments;
      d.interim = f.interim;
      if (dictationRef.current !== d) return;
      inputRef.current = dictated(d);
      setInput(inputRef.current);
      if (f.phraseEnded && !holdRef.current && recRef.current === rec) finishDictation(); // let go, and the phrase is complete
    };
    rec.onsoundstart = () => (soundRef.current = true);
    rec.onsoundend = () => (soundRef.current = false);
    rec.onerror = (e: { error: string }) => {
      if (e.error === "no-speech" || e.error === "aborted") return; // Chrome ends a quiet session; onend restarts it while the mic is on
      rb.toast({ type: "warning", message: tRef.current.micErrors[e.error] ?? tRef.current.speechError(e.error) });
      stopListening();
    };
    rec.onend = () => {
      if (recRef.current === rec) {
        // the next session starts its list afresh: keep this one's words
        d.final += d.session;
        d.segments.push(...d.sessionSegments);
        d.session = "";
        d.sessionSegments = [];
        d.interim = "";
        rec.start(); // the browser stops after a pause or a minute: keep going until the operator stops it
      } else {
        endedRef.current?.();
        endedRef.current = null;
      }
    };
    let started = false;
    rec.onstart = () => {
      started = true;
      if (recRef.current !== rec) return rec.abort(); // a restart that landed after the mic was closed
      setListening(true); // shown as listening only once the browser really listens
      void openMeter().then((m) => {
        if (recRef.current === rec) meterRef.current = m;
        else closeMeter(m);
      });
    };
    recRef.current = rec;
    try {
      rec.start();
    } catch (e) {
      recRef.current = null;
      rb.toast({ type: "warning", message: tRef.current.speechStartFailed(e instanceof Error ? e.message : String(e)) });
      return;
    }
    setTimeout(() => {
      if (recRef.current === rec && !started) rb.toast({ type: "warning", message: tRef.current.micSilent });
    }, 2500);
  };

  useEffect(
    () => () => {
      recRef.current?.abort();
      closeMeter(meterRef.current);
    },
    [],
  );

  /** Other ways the recogniser heard the dictated text, for the model to read it by: one sentence per rank of reading. */
  const spokenReadings = (text: string): string[] | undefined => {
    const d = dictationRef.current;
    const segments = [...d.segments, ...d.sessionSegments];
    if (!segments.length || !text.startsWith((d.base + d.final).trim())) return undefined;
    const ranks = Math.max(...segments.map((seg) => seg.length));
    const variants = Array.from({ length: ranks }, (_, k) => (d.base + segments.map((seg) => seg[k] ?? seg[0]).join("")).trim());
    return Array.from(new Set(variants));
  };

  /** The stop button: the backend ends the turn at its next check; what the turn already put on the Program page is taken back. */
  const cancel = async () => {
    const rid = ridRef.current;
    if (!rid) return;
    rb.action("chat/cancel", { rid }).catch(() => undefined);
    const before = treeBeforeRef.current;
    if (!hostProgram || before === undefined || !appliedRef.current) return;
    appliedRef.current = "";
    try {
      if (before && typeof before === "object" && !Array.isArray(before)) {
        for (const [component, steps] of Object.entries(before as Record<string, unknown[]>)) await hostProgram.setSteps(steps, { robotModel: component });
      } else if (Array.isArray(before)) await hostProgram.setSteps(before, scopeRef.current);
      rb.toast({ type: "info", message: tRef.current.reverted });
    } catch {
      rb.toast({ type: "warning", message: tRef.current.revertFailed });
    }
  };

  const send = async (raw?: string) => {
    if (recRef.current) {
      await settleDictation();
      if (raw === undefined) raw = inputRef.current;
    }
    const text = (raw ?? input).trim();
    if (!text || streaming || sendingRef.current) return;
    const spoken = spokenReadings(text);
    dictationRef.current = emptyDictation();
    sendingRef.current = true;
    pinnedRef.current = true; // the operator's own message always brings the list down
    const userMsg: Msg = { role: "user", text, at: Date.now() };
    const before = convRef.current;
    const rid = `${Date.now()}-${Math.random().toString(36).slice(2)}`;
    update((c) => ({ ...c, messages: [...c.messages, userMsg], pending: rid }));
    setInput("");
    setStreaming(true);
    setProgress({ since: Date.now(), steps: [] });
    ridRef.current = rid;
    const rollback = () => {
      ridRef.current = "";
      update(() => before);
      setInput(text);
      setStreaming(false);
    };
    try {
      const fresh = await loadConfig().catch(() => null);
      const current = await currentSteps(fresh ? Object.keys(fresh.robot_kinds ?? {}) : components);
      treeBeforeRef.current = current;
      const res = await rb.action<{
        ok: boolean;
        error?: string;
        newConversation?: string;
      }>("chat/send", {
        text,
        current,
        scope,
        rid,
        state: before.state,
        spoken,
        lang: tRef.current.lang,
      });
      if (!res.ok) {
        rollback();
        if (res.error === "no_api_key") rb.toast({ type: "warning", message: tRef.current.noKey });
        else rb.toast({ type: "warning", message: res.error ?? tRef.current.sendFailed });
      } else if (res.newConversation) {
        // program or task changed: the backend started over, so this message opens a new conversation
        const fresh = { ...newConversation(robotRef.current), messages: [userMsg], pending: rid };
        save(before);
        open(fresh);
        save(fresh);
        rb.toast({
          type: "info",
          message:
            res.newConversation === "task"
              ? tRef.current.newChatForTask
              : tRef.current.newChatForProgram,
        });
      }
    } catch (error) {
      rollback();
      const message = error instanceof Error ? error.message : "";
      if (message.includes("no_api_key")) rb.toast({ type: "warning", message: tRef.current.noKey });
      else rb.toast({ type: "danger", message: message || tRef.current.sendFailed });
    } finally {
      sendingRef.current = false;
    }
  };

  const reset = () => {
    if (streaming) return;
    dropMic();
    setListening(false);
    setInput("");
    open(newConversation(robotRef.current));
    setShowHistory(false);
  };

  const removeFromHistory = (id: string) => {
    remove(id);
    if (id === convRef.current.id) open(newConversation(robotRef.current));
  };
  const history = showHistory ? byRecent(saved).filter((c) => c.robot === robot) : null;

  const kinds = cfg?.robot_kinds ?? {};
  const suggestions = !cfg
    ? []
    : multi
      ? multiSuggestions(t, kinds, cfg.robot_aliases ?? {})
      : suggestionsFor(t, Object.values(kinds));
  const waiting = streaming && messages[messages.length - 1]?.role !== "assistant";

  return (
    <div
      className={`flex w-full min-w-[22rem] flex-col bg-bg-default text-fg-default ${
        compact ? "h-full min-h-0" : "h-[calc(var(--vh,1vh)*100-3.25rem)] min-h-[30rem]"
      }`}
    >
      <header className={`flex items-center gap-3 border-b-1 border-border-subtle px-4 ${compact ? "py-1" : "py-3"}`}>
        {!compact && <img src={pluginIcon} alt="" className="size-9 shrink-0 rounded-xl" />}
        <div className="min-w-0 flex-1">
          {!compact && <p className="truncate typo-compact-md-semibold">AI Program Builder</p>}
          <p className="flex items-center gap-1.5 truncate font-mono typo-body-2xs-normal text-fg-subtle">
            <span className={`size-1.5 shrink-0 rounded-full ${cfg ? "bg-fill-success" : "bg-fill-subtle"}`} />
            {cfg ? t.ready : t.connecting}
          </p>
        </div>
        <RBIconButton
          size="sm"
          variant={history ? "soft" : "transparent"}
          icon={<RBIcons.SvgClock />}
          aria-label={t.history}
          disabled={streaming}
          onClick={() => setShowHistory((v) => !v)}
        />
        <RBIconButton
          size="sm"
          variant="transparent"
          icon={<RBIcons.SvgPlusBold />}
          aria-label={t.newChat}
          disabled={streaming}
          onClick={reset}
        />
      </header>

      {stale && (
        <div className="flex items-center gap-2 border-b-1 border-border-subtle bg-fill-brand-subtlest px-4 py-2 typo-body-2xs-normal text-fg-default">
          <span className="min-w-0 flex-1 truncate">{t.updated}</span>
          <RBLabelButton size="2xs" variant="brand" onClick={() => window.location.reload()}>
            {t.reload}
          </RBLabelButton>
        </div>
      )}

      {history && (
        <div className="min-h-0 flex-1 overflow-y-auto px-2 py-2">
          {history.length === 0 && (
            <p className="p-4 text-center typo-body-xs-normal text-fg-subtle">{t.noHistory}</p>
          )}
          {history.map((c) => (
            <div
              key={c.id}
              className={`flex items-center gap-2 rounded-lg px-3 py-2 hover:bg-bg-raised ${c.id === conv.id ? "bg-bg-raised" : ""}`}
            >
              <RBLabelButton
                size="sm"
                variant="transparent"
                className="h-auto min-w-0 flex-1 justify-start overflow-hidden py-1.5 text-left [&>span]:min-w-0 [&>span]:w-full"
                onClick={() => {
                  open(c);
                  setShowHistory(false);
                }}
              >
                <span className="flex w-full min-w-0 flex-col items-start gap-0.5">
                  <span className="w-full truncate typo-body-xs-medium">{c.title || t.untitled}</span>
                  <span className="typo-body-2xs-normal text-fg-subtle">
                    {formatDay(c.updatedAt, t.locale)} · {t.messageCount(c.messages.length)}
                  </span>
                </span>
              </RBLabelButton>
              <RBIconButton
                size="xs"
                variant="transparent"
                icon={<RBIcons.SvgTrashBold />}
                aria-label={t.deleteChat}
                onClick={() => removeFromHistory(c.id)}
              />
            </div>
          ))}
        </div>
      )}

      <div
        ref={listRef}
        onWheel={() => (userScrollRef.current = true)}
        onTouchStart={() => (userScrollRef.current = true)}
        onPointerDown={() => (userScrollRef.current = true)}
        onKeyDown={() => (userScrollRef.current = true)}
        onScroll={(e) => {
          // rows laid out late (content-visibility) also move the bottom away: only the operator's own scroll unpins
          if (!userScrollRef.current) return;
          const el = e.currentTarget;
          pinnedRef.current = el.scrollHeight - el.scrollTop - el.clientHeight < 40;
        }}
        className={`min-h-0 flex-1 flex-col gap-1 overflow-y-auto px-4 py-4 ${history ? "hidden" : "flex"}`}
      >
        {messages.length === 0 && !waiting && (
          <div className="m-auto flex w-full max-w-[24rem] flex-col items-center gap-3 text-center">
            <div className="flex size-16 items-center justify-center rounded-2xl border-1 border-border-brand bg-fill-brand-subtlest text-fg-brand">
              <RBIcons.SvgRobotArmBold className="size-7" />
            </div>
            <p className="mt-2 typo-title-sm-semibold">{t.introTitle}</p>
            <p className="typo-body-xs-normal text-fg-subtle">
              {t.intro[0]}
              <strong className="font-semibold text-fg-default">Program</strong>
              {t.intro[1]}
            </p>
            {suggestions.length > 0 && (
              <p className="mt-4 w-full text-left typo-body-2xs-medium text-fg-subtle">{t.tryThese}</p>
            )}
            <div className="flex w-full flex-col gap-2">
              {suggestions.map(({ label, text, Icon }) => (
                <RBLabelButton
                  key={text}
                  size="sm"
                  variant="outlined"
                  className="h-auto rounded-xl px-3 py-3 text-left whitespace-normal [&>span]:w-full"
                  onClick={() => setInput(text)}
                >
                  <span className="flex w-full items-center gap-3">
                    <span className="flex size-9 shrink-0 items-center justify-center rounded-lg bg-bg-raised text-fg-subtle">
                      <Icon className="size-4" />
                    </span>
                    <span className="flex min-w-0 flex-1 flex-col gap-0.5">
                      <span className="typo-body-2xs-normal text-fg-subtle">{label}</span>
                      <span className="typo-body-xs-semibold text-fg-default">{text}</span>
                    </span>
                    <RBIcons.SvgArrowUpBold className="size-3.5 shrink-0 self-start rotate-45 text-fg-subtlest" />
                  </span>
                </RBLabelButton>
              ))}
            </div>
          </div>
        )}

        {messages.map((m, i) => {
          const live = streaming && i === messages.length - 1;
          return (
            <Row
              key={i}
              m={m}
              first={messages[i - 1]?.role !== m.role}
              last={messages[i + 1]?.role !== m.role || live}
              live={live}
            />
          );
        })}

        {/* only when the AI asked the operator to move the robot; it then reads the pose itself */}
        {!streaming && messages[messages.length - 1]?.askPose && (
          <div className="mt-1.5 flex pl-10">
            <RBLabelButton
              size="sm"
              variant="outlined"
              leadingIcon={<RBIcons.SvgRobotArmBold className="size-4" />}
              disabled={streaming}
              onClick={() => send(t.currentPoseMsg)}
            >
              {t.currentPose}
            </RBLabelButton>
          </div>
        )}

        {waiting && (
          <div className="mt-2 flex items-start gap-2">
            <div className="flex size-8 shrink-0 items-center justify-center rounded-xl bg-fill-brand-subtlest text-fg-brand">
              <RBIcons.SvgWand className="size-4" />
            </div>
            <Progress steps={progress.steps} since={progress.since || Date.now()} />
          </div>
        )}
      </div>

      {listening && <ListenOverlay text={input} held={held} meter={meterRef} sound={soundRef} />}
      <div className={`border-t-1 border-border-subtle px-4 ${compact ? "py-2" : "pt-4 pb-4"}`}>
        <div className="flex flex-col gap-2 rounded-xl border-1 border-border-subtle bg-bg-raised p-3 focus-within:border-border-brand">
          <RBTextArea
            className={`h-auto w-full resize-none border-0 bg-transparent p-0 outline-0 [&:hover]:bg-transparent ${compact ? "max-h-[5rem] min-h-[2.25rem]" : "max-h-[8rem] min-h-[3.5rem]"}`}
            aria-label={t.message}
            rows={1}
            value={input}
            placeholder={t.placeholder}
            handleChange={(v) => {
              setInput(v);
              if (!v) dictationRef.current = emptyDictation();
            }}
            onKeyDown={(e) => {
              if (e.key === "Enter" && !e.shiftKey && !e.nativeEvent.isComposing) {
                e.preventDefault();
                send();
              }
            }}
          />
          <div className="flex items-center gap-1.5">
            {!compact && (
              <p className="flex min-w-0 flex-1 items-center gap-1.5 overflow-hidden typo-body-2xs-normal whitespace-nowrap text-fg-subtlest">
                {listening ? (
                  <span className="truncate text-fg-brand">{t.listeningHint}</span>
                ) : (
                  <>
                    <Kbd>Enter</Kbd> {t.sendHint}{canListen ? ` · ${t.micHint}` : <> · <Kbd>Shift+Enter</Kbd> {t.newlineHint}</>}
                  </>
                )}
              </p>
            )}
            {canListen && (
              // push to talk: it listens only while held, so the room's noise between phrases stays out
              <RBIconButton
                size="sm"
                variant={listening ? "brand" : "transparent"}
                className={`ml-auto touch-none select-none ${listening ? "animate-pulse" : ""}`}
                icon={<MicIcon className="size-4" />}
                aria-label={t.holdToTalk}
                disabled={streaming}
                onPointerDown={(e: { preventDefault: () => void }) => {
                  e.preventDefault();
                  holdRef.current = true;
                  setHeld(true);
                  void startListening();
                }}
                onPointerUp={stopListening}
                onPointerCancel={stopListening}
                onPointerLeave={stopListening}
                onContextMenu={(e: { preventDefault: () => void }) => e.preventDefault()}
              />
            )}
            {streaming ? (
              <RBIconButton
                size="sm"
                variant="outlined"
                className={canListen ? "" : "ml-auto"}
                icon={<RBIcons.SvgStopBold />}
                aria-label={t.stop}
                onClick={() => void cancel()}
              />
            ) : (
              <RBIconButton
                size="sm"
                variant="brand"
                className={canListen ? "" : "ml-auto"}
                icon={<RBIcons.SvgArrowUpBold />}
                aria-label={t.send}
                disabled={!input.trim()}
                onClick={() => send()}
              />
            )}
          </div>
        </div>
      </div>
    </div>
  );
}
