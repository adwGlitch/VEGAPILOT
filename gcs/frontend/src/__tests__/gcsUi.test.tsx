import { afterEach, describe, expect, it, vi } from 'vitest';
import { cleanup, render, screen } from '@testing-library/react';
import '@testing-library/jest-dom/vitest';
import {
  ApiHttpError,
  apiSendSimCommand,
  apiUploadMission,
} from '../services/api';
import { isValidWsEnvelope } from '../services/wsClient';
import { ArtificialHorizon } from '../components/instruments/ArtificialHorizon';
import { MotorBarGrid } from '../components/instruments/MotorBarGrid';
import { StatusBadge } from '../components/instruments/StatusBadge';
import {
  formatAltitude,
  formatHeading,
  formatSpeed,
  formatVerticalSpeed,
} from '../utils/formatters';

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
});

describe('API client contracts', () => {
  it('resolves cleanly on HTTP 501 for apiUploadMission', async () => {
    const mockPayload = {
      supported: false,
      code: 'UNSUPPORTED_FIRMWARE_CAPABILITY',
      detail: 'Firmware mission upload unsupported in SIL ABI',
      mission_id: 'm-123',
      gcs_validation_passed: true,
      staged_for_preview: true,
    };

    vi.stubGlobal(
      'fetch',
      vi.fn().mockResolvedValue(
        new Response(JSON.stringify(mockPayload), {
          status: 501,
          headers: { 'Content-Type': 'application/json' },
        })
      )
    );

    const res = await apiUploadMission('m-123');
    expect(res.supported).toBe(false);
    expect(res.code).toBe('UNSUPPORTED_FIRMWARE_CAPABILITY');
    expect(res.staged_for_preview).toBe(true);
    expect(res.mission_id).toBe('m-123');
  });

  it('throws ApiHttpError with status, code, and detail on 409 conflict', async () => {
    vi.stubGlobal(
      'fetch',
      vi.fn().mockImplementation(() =>
        Promise.resolve(
          new Response(
            JSON.stringify({
              code: 'SIMULATION_NOT_ACTIVE',
              detail: 'Simulation must be running to dispatch commands',
              supported: true,
            }),
            {
              status: 409,
              headers: { 'Content-Type': 'application/json' },
            }
          )
        )
      )
    );

    await expect(apiSendSimCommand({ command: 'arm' })).rejects.toMatchObject({
      name: 'ApiHttpError',
      status: 409,
      code: 'SIMULATION_NOT_ACTIVE',
      detail: 'Simulation must be running to dispatch commands',
    });

    try {
      await apiSendSimCommand({ command: 'arm' });
    } catch (err) {
      expect(err).toBeInstanceOf(ApiHttpError);
    }
  });
});

describe('WebSocket envelope validation', () => {
  it('accepts valid schema_version 1.0.0 telemetry envelope', () => {
    expect(
      isValidWsEnvelope({
        schema_version: '1.0.0',
        type: 'telemetry',
        timestamp_ms: 1734781200123,
        sequence: 12,
        data: { sequence: 12 },
      })
    ).toBe(true);
  });

  it('rejects mismatched schema_version or unknown message types', () => {
    expect(
      isValidWsEnvelope({
        schema_version: '2.0.0',
        type: 'telemetry',
        timestamp_ms: 1734781200123,
        sequence: 12,
        data: {},
      })
    ).toBe(false);

    expect(
      isValidWsEnvelope({
        schema_version: '1.0.0',
        type: 'unknown_type',
        timestamp_ms: 1734781200123,
        sequence: 12,
        data: {},
      })
    ).toBe(false);
  });
});

describe('Aerospace instrument components', () => {
  it('renders ArtificialHorizon normally when CONNECTED and valid, and switches to overlay when stale/invalid', () => {
    const { rerender } = render(
      <ArtificialHorizon
        rollDeg={5.2}
        pitchDeg={-2.5}
        yawDeg={90}
        attitudeValid={true}
        connectionState="CONNECTED"
        altitudeM={25}
        groundSpeedMps={4.5}
        verticalSpeedMps={0.5}
      />
    );

    expect(screen.queryByTestId('pfd-unavailable-overlay')).not.toBeInTheDocument();
    expect(screen.getByText(/HDG 090°/)).toBeInTheDocument();

    rerender(
      <ArtificialHorizon
        rollDeg={5.2}
        pitchDeg={-2.5}
        yawDeg={90}
        attitudeValid={true}
        connectionState="STALE"
      />
    );
    expect(screen.getByTestId('pfd-unavailable-overlay')).toBeInTheDocument();
    expect(screen.getByText('ATTITUDE UNAVAILABLE / STALE')).toBeInTheDocument();

    rerender(
      <ArtificialHorizon
        rollDeg={5.2}
        pitchDeg={-2.5}
        yawDeg={90}
        attitudeValid={false}
        connectionState="CONNECTED"
      />
    );
    expect(screen.getByTestId('pfd-unavailable-overlay')).toBeInTheDocument();
  });

  it('renders distinct StatusBadge labels and handles null safely', () => {
    render(
      <div>
        <StatusBadge status="CONNECTED" />
        <StatusBadge status="STALE" />
        <StatusBadge status="DISCONNECTED" />
        <StatusBadge status="ARMED" />
        <StatusBadge status="EMERGENCY_STOP" />
        <StatusBadge status={null} />
      </div>
    );

    expect(screen.getByText('CONNECTED')).toBeInTheDocument();
    expect(screen.getByText('STALE')).toBeInTheDocument();
    expect(screen.getByText('DISCONNECTED')).toBeInTheDocument();
    expect(screen.getByText('ARMED')).toBeInTheDocument();
    expect(screen.getByText('EMERGENCY_STOP')).toBeInTheDocument();
    expect(screen.getByText('UNAVAILABLE')).toBeInTheDocument();
  });

  it('renders MotorBarGrid with SIL VIRTUAL tag and handles null PWM safely', () => {
    const { rerender } = render(
      <MotorBarGrid
        pwmUs={null}
        motorNorm={null}
        saturated={null}
        motorsAllowed={false}
      />
    );

    expect(screen.getByText('SIL VIRTUAL')).toBeInTheDocument();
    expect(screen.getByText('LOCKED 1000 us')).toBeInTheDocument();
    expect(screen.getAllByText('N/A').length).toBeGreaterThanOrEqual(4);

    rerender(
      <MotorBarGrid
        pwmUs={[1520, 1510, 1990, 1500]}
        motorNorm={[0.52, 0.51, 0.99, 0.5]}
        saturated={true}
        motorsAllowed={true}
      />
    );

    expect(screen.getByText('MOTORS ALLOWED')).toBeInTheDocument();
    expect(screen.getByText('SATURATED')).toBeInTheDocument();
    expect(screen.getByText('1990 us')).toBeInTheDocument();
  });
});

describe('Formatters & Unit Conversions', () => {
  it('formats null/NaN as N/A and converts METRIC vs AVIATION cleanly', () => {
    expect(formatAltitude(null, 'METRIC')).toBe('N/A');
    expect(formatAltitude(Number.NaN, 'AVIATION')).toBe('N/A');
    expect(formatAltitude(10, 'METRIC', 1)).toBe('10.0 m');
    expect(formatAltitude(10, 'AVIATION', 2)).toBe('32.8 ft');
    expect(formatSpeed(10, 'METRIC', 1)).toBe('10.0 m/s');
    expect(formatSpeed(10, 'AVIATION', 2)).toBe('19.4 kt');
    expect(formatVerticalSpeed(1, 'AVIATION')).toBe('+197 fpm');
    expect(formatHeading(-90)).toBe('270°');
  });
});
