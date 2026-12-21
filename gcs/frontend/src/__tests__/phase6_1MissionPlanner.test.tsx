import { afterEach, describe, expect, it, vi } from 'vitest';
import { cleanup, fireEvent, render, screen } from '@testing-library/react';
import '@testing-library/jest-dom/vitest';
import { MissionUploadPanel } from '../components/instruments/MissionUploadPanel';
import type { WaypointInput } from '../types/gcs';

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
});

const sampleWps: WaypointInput[] = [
  {
    seq: 0,
    lat_deg: 13.0001,
    lon_deg: 77.5001,
    rel_alt_m: 15,
    acceptance_radius_m: 2,
    max_speed_mps: 3,
    dwell_ms: 5000,
  },
];

describe('Phase 6.1 MissionUploadPanel', () => {
  it('requires explicit confirmation before triggering upload', () => {
    const onConfirm = vi.fn();
    const onCancel = vi.fn();
    render(
      <MissionUploadPanel
        lifecycleStatus="LOCALLY_VALIDATED"
        missionName="NIDAR-Test"
        missionId="msn-1"
        uploadedWaypoints={sampleWps}
        confirmOpen={true}
        busy={false}
        lastResult={null}
        history={[]}
        error={null}
        onConfirmUpload={onConfirm}
        onCancelConfirm={onCancel}
        onVerifyReadback={vi.fn()}
        onRefreshHistory={vi.fn()}
      />
    );

    expect(screen.getByTestId('upload-confirm-dialog')).toBeInTheDocument();
    expect(screen.getByTestId('mission-lifecycle-badge')).toHaveTextContent('LOCALLY_VALIDATED');
    expect(onConfirm).not.toHaveBeenCalled();

    fireEvent.click(screen.getByText('Confirm & Upload via MAVLink v2'));
    expect(onConfirm).toHaveBeenCalledTimes(1);

    fireEvent.click(screen.getByText('Cancel'));
    expect(onCancel).toHaveBeenCalledTimes(1);
  });

  it('shows firmware ACK, readback comparison mismatch, and execution lock', () => {
    render(
      <MissionUploadPanel
        lifecycleStatus="FIRMWARE_ACCEPTED"
        missionName="NIDAR-Test"
        missionId="msn-1"
        uploadedWaypoints={sampleWps}
        confirmOpen={false}
        busy={false}
        lastResult={{
          transaction_id: 'tx-abc123',
          mission_id: 'msn-1',
          status: 'FIRMWARE_ACCEPTED',
          supported: true,
          accepted: true,
          ack_code: 0,
          ack_name: 'MAV_MISSION_ACCEPTED',
          uploaded_count: 1,
          readback_verified: false,
          readback_waypoints: [
            {
              seq: 0,
              lat_deg: 13.0001,
              lon_deg: 77.5001,
              rel_alt_m: 18,
              dwell_ms: 5000,
            },
          ],
          diff_notes: ['WP0 alt mismatch'],
          firmware_execution_activated: false,
          note: 'Stored != Active',
        }}
        history={[
          {
            transaction_id: 'tx-abc123',
            mission_id: 'msn-1',
            mission_name: 'NIDAR-Test',
            status: 'FIRMWARE_ACCEPTED',
            supported: true,
            accepted: true,
            ack_code: 0,
            ack_name: 'MAV_MISSION_ACCEPTED',
            uploaded_count: 1,
            readback_verified: false,
            readback_waypoints: [],
            diff_notes: [],
            firmware_execution_activated: false,
            note: '',
          },
        ]}
        error={null}
        onConfirmUpload={vi.fn()}
        onCancelConfirm={vi.fn()}
        onVerifyReadback={vi.fn()}
        onRefreshHistory={vi.fn()}
      />
    );

    expect(screen.getByText('tx-abc123')).toBeInTheDocument();
    expect(screen.getAllByText(/MAV_MISSION_ACCEPTED/).length).toBeGreaterThanOrEqual(2);
    expect(screen.getByText('WP0 alt mismatch')).toBeInTheDocument();
    expect(screen.getByText('DIFF')).toBeInTheDocument();
    expect(screen.getByText(/UNSUPPORTED \(MANUAL\)/)).toBeInTheDocument();
    expect(screen.getByText(/Recent Upload Transactions/)).toBeInTheDocument();
  });
});
