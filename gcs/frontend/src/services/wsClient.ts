import type { WsEnvelope, WsMessageType } from '../types/gcs';

export type WsConnectionState = 'CONNECTING' | 'OPEN' | 'CLOSED';

const VALID_MESSAGE_TYPES = new Set<WsMessageType>([
  'telemetry',
  'vehicle_status',
  'mission_status',
  'alert',
  'simulation_status',
  'connection_status',
  'system_event',
]);

export interface TelemetryWsOptions {
  url?: string;
  pingIntervalMs?: number;
  minBackoffMs?: number;
  maxBackoffMs?: number;
  onStateChange?: (state: WsConnectionState) => void;
  onMessage?: (envelope: WsEnvelope) => void;
  onDisconnect?: (event?: CloseEvent) => void;
  onReconnect?: () => void;
  onProtocolError?: (reason: string) => void;
}

export function deriveTelemetryWsUrl(): string {
  if (typeof window === 'undefined' || !window.location?.host) {
    return 'ws://127.0.0.1:8000/ws/telemetry';
  }
  const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  return `${protocol}//${window.location.host}/ws/telemetry`;
}

export function isValidWsEnvelope(payload: unknown): payload is WsEnvelope {
  if (!payload || typeof payload !== 'object' || Array.isArray(payload)) {
    return false;
  }
  const obj = payload as Record<string, unknown>;
  if (obj.schema_version !== '1.0.0') return false;
  if (typeof obj.type !== 'string' || !VALID_MESSAGE_TYPES.has(obj.type as WsMessageType)) {
    return false;
  }
  if (typeof obj.timestamp_ms !== 'number' || !Number.isFinite(obj.timestamp_ms)) return false;
  if (typeof obj.sequence !== 'number' || !Number.isFinite(obj.sequence)) return false;
  if (!obj.data || typeof obj.data !== 'object' || Array.isArray(obj.data)) return false;
  return true;
}

export class TelemetryWsClient {
  private readonly url: string;
  private readonly pingIntervalMs: number;
  private readonly minBackoffMs: number;
  private readonly maxBackoffMs: number;
  private readonly callbacks: TelemetryWsOptions;

  private ws: WebSocket | null = null;
  private reconnectTimer: number | null = null;
  private pingTimer: number | null = null;
  private attempt = 0;
  private manualDisconnect = false;
  private hasConnectedOnce = false;
  private state: WsConnectionState = 'CLOSED';

  constructor(options: TelemetryWsOptions = {}) {
    this.callbacks = options;
    this.url = options.url ?? deriveTelemetryWsUrl();
    this.pingIntervalMs = options.pingIntervalMs ?? 5000;
    this.minBackoffMs = options.minBackoffMs ?? 500;
    this.maxBackoffMs = options.maxBackoffMs ?? 4000;
  }

  getState(): WsConnectionState {
    return this.state;
  }

  connect(): void {
    this.manualDisconnect = false;
    this.clearReconnectTimer();

    if (
      this.ws &&
      (this.ws.readyState === WebSocket.OPEN || this.ws.readyState === WebSocket.CONNECTING)
    ) {
      return;
    }

    this.setState('CONNECTING');
    let socket: WebSocket;
    try {
      socket = new WebSocket(this.url);
    } catch (err) {
      this.setState('CLOSED');
      this.callbacks.onProtocolError?.(
        err instanceof Error ? err.message : 'Failed to instantiate WebSocket'
      );
      this.scheduleReconnect();
      return;
    }

    this.ws = socket;

    socket.onopen = () => {
      if (this.ws !== socket) return;
      const reconnecting = this.hasConnectedOnce;
      this.hasConnectedOnce = true;
      this.attempt = 0;
      this.setState('OPEN');
      this.startPingLoop();
      this.sendPing();
      if (reconnecting) {
        this.callbacks.onReconnect?.();
      }
    };

    socket.onmessage = (event: MessageEvent<unknown>) => {
      if (this.ws !== socket) return;
      if (typeof event.data !== 'string') {
        this.callbacks.onProtocolError?.('Received non-text WebSocket frame');
        return;
      }
      let parsed: unknown;
      try {
        parsed = JSON.parse(event.data);
      } catch {
        this.callbacks.onProtocolError?.('Received invalid JSON WebSocket frame');
        return;
      }
      if (!isValidWsEnvelope(parsed)) {
        this.callbacks.onProtocolError?.(
          'WebSocket frame failed schema_version === "1.0.0" envelope check'
        );
        return;
      }
      this.callbacks.onMessage?.(parsed);
    };

    socket.onerror = () => {
      // Browser fires onclose immediately after onerror; state & retry handled in onclose.
    };

    socket.onclose = (event: CloseEvent) => {
      if (this.ws !== socket) return;
      this.stopPingLoop();
      this.ws = null;
      this.setState('CLOSED');
      this.callbacks.onDisconnect?.(event);
      if (!this.manualDisconnect) {
        this.scheduleReconnect();
      }
    };
  }

  disconnect(): void {
    this.manualDisconnect = true;
    this.clearReconnectTimer();
    this.stopPingLoop();
    if (this.ws) {
      const socket = this.ws;
      this.ws = null;
      try {
        socket.close(1000, 'Client disconnect');
      } catch {
        // Ignore close errors during teardown.
      }
    }
    this.setState('CLOSED');
  }

  sendPing(): void {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      try {
        this.ws.send(JSON.stringify({ type: 'ping' }));
      } catch {
        // Ignore transient send failures; onclose handles recovery.
      }
    }
  }

  private setState(next: WsConnectionState): void {
    if (this.state !== next) {
      this.state = next;
      this.callbacks.onStateChange?.(next);
    }
  }

  private startPingLoop(): void {
    this.stopPingLoop();
    this.pingTimer = window.setInterval(() => {
      this.sendPing();
    }, this.pingIntervalMs);
  }

  private stopPingLoop(): void {
    if (this.pingTimer !== null) {
      window.clearInterval(this.pingTimer);
      this.pingTimer = null;
    }
  }

  private clearReconnectTimer(): void {
    if (this.reconnectTimer !== null) {
      window.clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }

  private scheduleReconnect(): void {
    if (this.manualDisconnect || this.reconnectTimer !== null) return;
    const delayMs = Math.min(this.maxBackoffMs, this.minBackoffMs * Math.pow(2, this.attempt));
    this.attempt += 1;
    this.reconnectTimer = window.setTimeout(() => {
      this.reconnectTimer = null;
      if (!this.manualDisconnect) {
        this.connect();
      }
    }, delayMs);
  }
}
