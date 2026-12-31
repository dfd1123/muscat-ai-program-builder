/**
 * Conversations live in the browser (`createRbStore` over IndexedDB scoped to this plugin; the host deletes it
 * when the plugin is uninstalled). The backend keeps no chat: every request carries `state` and the reply
 * brings the updated, already-compacted state back.
 */
import { createRbStore } from "@rainbow-robotics/plugin-ui/react";

export type Msg = { role: "user" | "assistant"; text: string; error?: boolean; at?: number; askPose?: boolean };
export type Draft = { name: string; commands: unknown[]; preview: string[] };
/** Opaque to the UI: what the backend needs to continue (model messages, pending questions…). */
export type BackendState = Record<string, unknown> & {
  transcript?: { role: string; text: string; at?: number; ask_pose?: boolean; error?: boolean }[];
};

export type Conversation = {
  id: string;
  /** robot_model from robot-info: each robot keeps its own conversations */
  robot?: string;
  title: string;
  createdAt: number;
  updatedAt: number;
  messages: Msg[];
  draft: Draft | null;
  state: BackendState | null;
  /** rid of a request still running when the panel closed; picked up when it opens again */
  pending?: string;
};

export const MAX_CONVERSATIONS = 20;
export const MAX_AGE_MS = 30 * 24 * 60 * 60 * 1000;

export const newConversation = (robot = ""): Conversation => {
  const now = Date.now();
  return {
    id: `${now}-${Math.random().toString(36).slice(2, 8)}`,
    robot,
    title: "",
    createdAt: now,
    updatedAt: now,
    messages: [],
    draft: null,
    state: null,
  };
};

export const titleOf = (messages: Msg[]) => (messages.find((m) => m.role === "user")?.text ?? "").slice(0, 40);

export const byRecent = (all: Record<string, Conversation>) =>
  Object.values(all).sort((a, b) => b.updatedAt - a.updatedAt);

/** Per robot keep the newest MAX_CONVERSATIONS and nothing older than MAX_AGE_MS (`keepId`, the open one, always stays). */
export function prune(
  all: Record<string, Conversation>,
  keepId?: string | null,
  now = Date.now(),
): Record<string, Conversation> {
  const cutoff = now - MAX_AGE_MS;
  const seen: Record<string, number> = {};
  return Object.fromEntries(
    byRecent(all)
      .filter((c) => {
        const n = (seen[c.robot ?? ""] = (seen[c.robot ?? ""] ?? 0) + 1);
        return c.id === keepId || (n <= MAX_CONVERSATIONS && c.updatedAt >= cutoff);
      })
      .map((c) => [c.id, c]),
  );
}

type Conversations = {
  conversations: Record<string, Conversation>;
  /** robot -> the conversation to reopen on that robot */
  currentIds: Record<string, string>;
  save: (c: Conversation) => void;
  select: (c: Conversation) => void;
  remove: (id: string) => void;
  expire: () => void;
};

export const useConversations = createRbStore<Conversations>(
  (set) => ({
    conversations: {},
    currentIds: {},
    /** Store the conversation and make it the one to reopen. An empty "new chat" is not worth a slot. */
    save: (c: Conversation) => {
      if (!c.messages.length) return;
      set((s) => ({
        conversations: prune({ ...s.conversations, [c.id]: { ...c, title: c.title || titleOf(c.messages) } }, c.id),
        currentIds: { ...s.currentIds, [c.robot ?? ""]: c.id },
      }));
    },
    select: (c: Conversation) => set((s) => ({ currentIds: { ...s.currentIds, [c.robot ?? ""]: c.id } })),
    remove: (id: string) =>
      set((s) => {
        const { [id]: _gone, ...rest } = s.conversations;
        return { conversations: rest };
      }),
    /** Drop expired conversations even when nothing new is saved (a chat left alone for a month). */
    expire: () => set((s) => ({ conversations: prune(s.conversations) })),
  }),
  { name: "conversations" },
);
