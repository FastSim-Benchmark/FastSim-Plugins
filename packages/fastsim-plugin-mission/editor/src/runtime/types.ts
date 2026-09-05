export type JsonValue = null | boolean | number | string | JsonValue[] | JsonObject;
export interface JsonObject { [key: string]: JsonValue }

export interface ControlIdentity {
  readonly run_id: string;
  readonly plugin_instance: string;
  readonly plan_digest: string;
  readonly blueprint_digest: string;
  readonly execution_id: string;
}

export interface ConnectionEvent {
  identity: ControlIdentity;
  socketPath: string;
}

export interface RuntimeConnection extends ConnectionEvent {
  socket: string;
}

export type ValueReference = {
  representation: 'inline';
  value: JsonValue;
  value_id?: string;
  sha256?: string;
  byte_size?: number;
} | {
  representation: 'reference';
  value_id: string;
  sha256: string;
  byte_size: number;
};

export interface RuntimeActivation {
  invocation_id: string;
  domain_id?: string;
  parent_invocation_id: string | null;
  node_id: string;
  node_key: string;
  kind: string;
  state: string;
  inputs?: ValueReference;
  locals?: ValueReference;
  arguments?: ValueReference;
  outputs?: ValueReference;
  resources?: ValueReference;
  blocked_by?: ValueReference;
  started_monotonic_s?: number;
  finished_monotonic_s?: number;
}

export interface RuntimeSnapshot {
  identity: ControlIdentity;
  revision: number;
  generation: number | null;
  state: string;
  paused_dispatch: boolean;
  total: number;
  offset: number;
  next_offset: number;
  has_more: boolean;
  nodes: RuntimeActivation[];
  breakpoints: ValueReference;
  resources: ValueReference;
  inputs?: ValueReference;
  result: ValueReference | null;
  evaluation: ValueReference | null;
}

export interface RuntimeEvent extends JsonObject {
  sequence: number;
  kind: string;
  execution_id: string;
}

export interface EventPage {
  revision: number;
  cursor: number;
  has_more: boolean;
  events: RuntimeEvent[];
}

export type RuntimeEventUpdate = { kind: 'events'; page: EventPage }
  | { kind: 'rebuild'; snapshot: RuntimeSnapshot; cursor: number };

export interface SnapshotReadOptions {
  signal?: AbortSignal;
  maxNodes?: number;
  maxBytes?: number;
  timeoutMs?: number;
  maxRestarts?: number;
  onHead?: (snapshot: RuntimeSnapshot) => void;
}

export interface CommandReceipt {
  command_id: string;
  status: 'accepted';
  revision: number;
  state: string;
}

export type CommandKind = 'pause_dispatch' | 'resume_dispatch' | 'step_node' | 'cancel_scope' | 'set_breakpoints';
export type ControlMethod = 'snapshot' | 'events' | 'value' | 'command' | 'command_status';

export interface LoadedValue {
  value: JsonValue;
  text: string;
  sha256: string;
  byteLength: number;
  integrity?: 'reference-digest' | 'file-bytes';
}
