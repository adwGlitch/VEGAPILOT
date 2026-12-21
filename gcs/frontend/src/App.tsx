import React from 'react';
import { GcsProvider, useGcs } from './context/GcsContext';
import { AppShell } from './components/layout/AppShell';
import { OverviewPage } from './pages/OverviewPage';
import { LiveFlightMapPage } from './pages/LiveFlightMapPage';
import { TelemetryDashboardPage } from './pages/TelemetryDashboardPage';
import MissionPlannerPage from './pages/MissionPlannerPage';
import { MissionMonitorPage } from './pages/MissionMonitorPage';
import { VehicleConfigPage } from './pages/VehicleConfigPage';
import { SimulationLabPage } from './pages/SimulationLabPage';
import { SensorHealthPage } from './pages/SensorHealthPage';
import { FlightModesSafetyPage } from './pages/FlightModesSafetyPage';
import { EventLogPage } from './pages/EventLogPage';
import { SystemDiagnosticsPage } from './pages/SystemDiagnosticsPage';
import { SettingsAboutPage } from './pages/SettingsAboutPage';

interface ErrorBoundaryState {
  error: Error | null;
}

class ScreenErrorBoundary extends React.Component<
  { children: React.ReactNode; screenKey: string },
  ErrorBoundaryState
> {
  constructor(props: { children: React.ReactNode; screenKey: string }) {
    super(props);
    this.state = { error: null };
  }

  static getDerivedStateFromError(error: Error): ErrorBoundaryState {
    return { error };
  }

  componentDidUpdate(prevProps: { screenKey: string }): void {
    if (prevProps.screenKey !== this.props.screenKey && this.state.error) {
      this.setState({ error: null });
    }
  }

  render() {
    if (this.state.error) {
      return (
        <div className="gcs-panel p-4 border-red-500/70 space-y-2 font-mono-tech text-xs">
          <div className="text-red-300 font-bold uppercase">
            Screen Render Exception ({this.props.screenKey})
          </div>
          <div className="text-slate-300">{this.state.error.message}</div>
          <button
            type="button"
            onClick={() => this.setState({ error: null })}
            className="px-3 py-1 rounded bg-[#151e28] border border-[#2a3748] text-slate-200 cursor-pointer"
          >
            RETRY VIEW
          </button>
        </div>
      );
    }
    return this.props.children;
  }
}

const ScreenRouter: React.FC = () => {
  const { activeScreen } = useGcs();

  const renderScreen = () => {
    switch (activeScreen) {
      case 'overview':
        return <OverviewPage />;
      case 'map':
        return <LiveFlightMapPage />;
      case 'telemetry':
        return <TelemetryDashboardPage />;
      case 'mission-planner':
        return <MissionPlannerPage />;
      case 'mission-monitor':
        return <MissionMonitorPage />;
      case 'vehicle-config':
        return <VehicleConfigPage />;
      case 'sim-lab':
        return <SimulationLabPage />;
      case 'sensor-health':
        return <SensorHealthPage />;
      case 'flight-modes':
        return <FlightModesSafetyPage />;
      case 'events':
        return <EventLogPage />;
      case 'diagnostics':
        return <SystemDiagnosticsPage />;
      case 'settings':
        return <SettingsAboutPage />;
      default:
        return <OverviewPage />;
    }
  };

  return (
    <AppShell>
      <ScreenErrorBoundary screenKey={activeScreen}>{renderScreen()}</ScreenErrorBoundary>
    </AppShell>
  );
};

export const App: React.FC = () => {
  return (
    <GcsProvider>
      <ScreenRouter />
    </GcsProvider>
  );
};

export default App;
