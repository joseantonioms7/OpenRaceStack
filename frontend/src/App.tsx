import React, { useState, useEffect, useMemo } from 'react';
import {
  Box,
  CssBaseline,
  ThemeProvider,
  Tabs,
  Tab,
  Typography,
  Paper,
  Snackbar,
  Alert,
  Chip,
} from '@mui/material';
import type { PaletteMode } from '@mui/material';
import { createAppTheme } from './theme/theme';
import { Navbar } from './components/common/Navbar';
import { Sidebar, WORKSPACES } from './components/common/Sidebar';
import type { WorkspaceId } from './components/common/Sidebar';
import { LiveCockpit } from './components/monitoring/LiveCockpit';
import { VehicleCatalog } from './components/vehicles/VehicleCatalog';
import { CircuitList } from './components/circuits/CircuitList';
import { SessionManager } from './components/sessions/SessionManager';
import { LocalizationAnalytics } from './components/analytics/LocalizationAnalytics';
import { VehicleAnalytics } from './components/analytics/VehicleAnalytics';
import { SensorDiagnostics } from './components/sensors/SensorDiagnostics';
import { NavigationQuality } from './components/analytics/NavigationQuality';
import { SafetyEvents } from './components/monitoring/SafetyEvents';
import { FleetComparisons } from './components/vehicles/FleetComparisons';
import { ReplayScrubber } from './components/replay/ReplayScrubber';
import { KPIScorecardTable } from './components/kpis/KPIScorecardTable';
import { ReportGenerator } from './components/reports/ReportGenerator';

import { TelemetryFrame } from './types';
import { telemetryWs } from './api/websocket';

export const App: React.FC = () => {
  const [colorMode, setColorMode] = useState<PaletteMode>(() => {
    const saved = window.localStorage.getItem('openracestack-theme');
    return saved === 'light' ? 'light' : 'dark';
  });
  const [sidebarCollapsed, setSidebarCollapsed] = useState(false);
  const [activeWorkspace, setActiveWorkspace] = useState<WorkspaceId>('mission');
  const [activeTabByWorkspace, setActiveTabByWorkspace] = useState<Record<WorkspaceId, string>>({
    mission: 'cockpit',
    fleet: 'vehicles',
    analytics: 'dynamics',
    testing: 'sessions',
    validation: 'kpis',
  });
  const [currentFrame, setCurrentFrame] = useState<TelemetryFrame | null>(null);
  const [toast, setToast] = useState<{ open: boolean; message: string; severity: 'success' | 'info' | 'warning' | 'error' }>({
    open: false,
    message: '',
    severity: 'info',
  });

  const theme = useMemo(() => createAppTheme(colorMode), [colorMode]);

  const handleToggleColorMode = () => {
    setColorMode((prev) => {
      const next = prev === 'dark' ? 'light' : 'dark';
      window.localStorage.setItem('openracestack-theme', next);
      return next;
    });
  };

  const handleNotify = (message: string, severity: 'success' | 'info' | 'warning' | 'error' = 'info') => {
    setToast({ open: true, message, severity });
  };

  const navigateTo = (workspace: WorkspaceId, tab?: string) => {
    setActiveWorkspace(workspace);
    if (tab) {
      setActiveTabByWorkspace((prev) => ({ ...prev, [workspace]: tab }));
    }
  };

  useEffect(() => {
    telemetryWs.connect();
    const unsubscribe = telemetryWs.subscribe((frame) => {
      setCurrentFrame(frame);
    });
    return () => {
      unsubscribe();
      telemetryWs.disconnect();
    };
  }, []);

  const currentWorkspaceDef = WORKSPACES.find((w) => w.id === activeWorkspace) || WORKSPACES[0];
  const currentTabId = activeTabByWorkspace[activeWorkspace] || currentWorkspaceDef.tabs[0].id;
  const currentTabDef = currentWorkspaceDef.tabs.find((t) => t.id === currentTabId) || currentWorkspaceDef.tabs[0];

  const renderActiveView = () => {
    switch (`${activeWorkspace}:${currentTabId}`) {
      case 'mission:cockpit':
        return <LiveCockpit currentFrame={currentFrame} onNavigate={navigateTo} />;
      case 'mission:safety':
        return <SafetyEvents />;
      case 'fleet:vehicles':
        return <VehicleCatalog />;
      case 'fleet:circuits':
        return <CircuitList />;
      case 'fleet:comparisons':
        return <FleetComparisons />;
      case 'analytics:dynamics':
        return <VehicleAnalytics />;
      case 'analytics:localization':
        return <LocalizationAnalytics />;
      case 'analytics:navigation':
        return <NavigationQuality />;
      case 'testing:sessions':
        return <SessionManager />;
      case 'testing:sensors':
        return <SensorDiagnostics />;
      case 'testing:replay':
        return <ReplayScrubber />;
      case 'validation:kpis':
        return <KPIScorecardTable />;
      case 'validation:reports':
        return <ReportGenerator />;
      default:
        return <LiveCockpit currentFrame={currentFrame} onNavigate={navigateTo} />;
    }
  };

  return (
    <ThemeProvider theme={theme}>
      <CssBaseline />
      <Box sx={{ display: 'flex', flexDirection: 'column', minHeight: '100vh', bgcolor: 'background.default' }}>
        <Navbar
          currentFrame={currentFrame}
          colorMode={colorMode}
          onToggleColorMode={handleToggleColorMode}
          sidebarCollapsed={sidebarCollapsed}
          onToggleSidebar={() => setSidebarCollapsed((c) => !c)}
          onNotify={handleNotify}
        />

        <Box sx={{ display: 'flex', flex: 1, overflow: 'hidden' }}>
          <Sidebar
            activeWorkspace={activeWorkspace}
            onSelectWorkspace={setActiveWorkspace}
            collapsed={sidebarCollapsed}
          />

          <Box
            component="main"
            sx={{
              flex: 1,
              overflowY: 'auto',
              height: 'calc(100vh - 68px)',
              bgcolor: 'background.default',
              display: 'flex',
              flexDirection: 'column',
            }}
          >
            {/* Unified Workspace Header + Sub-Tab Bar */}
            <Paper
              square
              elevation={0}
              sx={{
                px: 3,
                pt: 2,
                pb: 0,
                borderTop: 0,
                borderLeft: 0,
                borderRight: 0,
                bgcolor: 'background.paper',
              }}
            >
              <Box sx={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', flexWrap: 'wrap', gap: 1, mb: 1 }}>
                <Box>
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 1.25 }}>
                    <Typography variant="h6" sx={{ fontWeight: 800, color: 'text.primary' }}>
                      {currentWorkspaceDef.label}
                    </Typography>
                    <Chip
                      label={currentTabDef.label}
                      size="small"
                      color="primary"
                      variant="outlined"
                      sx={{ height: 22, fontWeight: 700, fontSize: '0.72rem' }}
                    />
                  </Box>
                  <Typography variant="body2" sx={{ color: 'text.secondary', mt: 0.35, fontSize: '0.84rem' }}>
                    {currentTabDef.hint}
                  </Typography>
                </Box>
              </Box>

              <Tabs
                value={currentTabId}
                onChange={(_, newTab) =>
                  setActiveTabByWorkspace((prev) => ({ ...prev, [activeWorkspace]: newTab }))
                }
                textColor="primary"
                indicatorColor="primary"
                variant="scrollable"
                scrollButtons="auto"
              >
                {currentWorkspaceDef.tabs.map((t) => (
                  <Tab key={t.id} value={t.id} label={t.label} />
                ))}
              </Tabs>
            </Paper>

            {/* Active Workspace Content */}
            <Box sx={{ flex: 1 }}>
              {renderActiveView()}
            </Box>
          </Box>
        </Box>

        <Snackbar
          open={toast.open}
          autoHideDuration={3200}
          onClose={() => setToast((t) => ({ ...t, open: false }))}
          anchorOrigin={{ vertical: 'bottom', horizontal: 'right' }}
        >
          <Alert
            onClose={() => setToast((t) => ({ ...t, open: false }))}
            severity={toast.severity}
            variant="filled"
            sx={{ fontWeight: 600 }}
          >
            {toast.message}
          </Alert>
        </Snackbar>
      </Box>
    </ThemeProvider>
  );
};
