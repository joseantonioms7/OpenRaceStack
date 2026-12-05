import React from 'react';
import {
  Box,
  List,
  ListItemButton,
  ListItemIcon,
  ListItemText,
  Typography,
  Tooltip,
  Chip,
} from '@mui/material';
import { useTheme } from '@mui/material/styles';
import {
  Gauge,
  Car,
  TrendingUp,
  FlaskConical,
  ShieldCheck,
} from 'lucide-react';

export type WorkspaceId =
  | 'mission'
  | 'fleet'
  | 'analytics'
  | 'testing'
  | 'validation';

export interface WorkspaceDefinition {
  id: WorkspaceId;
  label: string;
  shortDesc: string;
  description: string;
  icon: React.ReactNode;
  tabs: { id: string; label: string; hint: string }[];
}

export const WORKSPACES: WorkspaceDefinition[] = [
  {
    id: 'mission',
    label: 'Live Mission Control',
    shortDesc: 'Track map, controls & alerts',
    description: 'Monitor real-time 20 Hz trajectory tracking, switch controllers on the fly, and inspect active safety alerts.',
    icon: <Gauge size={20} />,
    tabs: [
      { id: 'cockpit', label: 'Live Cockpit', hint: 'Real-time 2D track map, steering/throttle bars, and rolling speed/error telemetry' },
      { id: 'safety', label: 'Safety & Alerts', hint: 'Emergency stop interlock log, corridor breaches, and mitigation timeline' },
    ],
  },
  {
    id: 'fleet',
    label: 'Vehicles & Tracks',
    shortDesc: 'Fleet specs & 23 circuits',
    description: 'Browse and select vehicle platforms (F1TENTH, RoboRacer, Dallara AV-21, Robotaxi), compare benchmarks, or load any of the 23 Grand Prix tracks.',
    icon: <Car size={20} />,
    tabs: [
      { id: 'vehicles', label: 'Vehicle Catalog', hint: 'Inspect, create, or activate vehicle platforms and sensor extrinsics' },
      { id: 'circuits', label: '23 Proving Grounds', hint: 'Preview track layouts and switch the active simulation circuit' },
      { id: 'comparisons', label: 'Fleet Benchmarks', hint: 'Side-by-side performance comparison across vehicle scales' },
    ],
  },
  {
    id: 'analytics',
    label: 'Analytics & Dynamics',
    shortDesc: 'EKF/ESKF, slip & tracking',
    description: 'Inspect vehicle dynamics envelopes (G-G forces, sideslip), Dual-Stack EKF/ESKF localization accuracy, and path-following efficiency.',
    icon: <TrendingUp size={20} />,
    tabs: [
      { id: 'dynamics', label: 'Vehicle Dynamics', hint: 'Tire sideslip angle, lateral G-load, curvature, and actuator envelope' },
      { id: 'localization', label: 'Localization (EKF / ESKF)', hint: 'Position RMSE, CEP50/95, and Kalman filter innovation residuals' },
      { id: 'navigation', label: 'Navigation Quality', hint: 'Cross-track RMSE, heading alignment, and path tracking efficiency' },
    ],
  },
  {
    id: 'testing',
    label: 'Testing & Replay',
    shortDesc: 'Sessions, faults & playback',
    description: 'Run structured proving ground test campaigns, inject controlled sensor faults (GNSS dropout, multipath), and scrub through recorded telemetry.',
    icon: <FlaskConical size={20} />,
    tabs: [
      { id: 'sessions', label: 'Test Sessions', hint: 'Create, arm, start, pause, and review multi-lap test campaigns' },
      { id: 'sensors', label: 'Sensor Health & Faults', hint: 'Monitor NIS health matrix and inject GNSS/LiDAR/IMU disturbances' },
      { id: 'replay', label: 'Incident Replay', hint: 'Scrub through time-indexed telemetry frames and auto-bookmarked incidents' },
    ],
  },
  {
    id: 'validation',
    label: 'Validation & Reports',
    shortDesc: 'ISO 21448 KPIs & exports',
    description: 'Evaluate automated pass/fail compliance against 7 ISO 21448 (SOTIF) safety rules and export formal audit dossiers in Markdown or HTML.',
    icon: <ShieldCheck size={20} />,
    tabs: [
      { id: 'kpis', label: 'ISO 21448 KPI Scorecard', hint: 'Automated 7-rule regulatory compliance checks and pass/fail verdicts' },
      { id: 'reports', label: 'Validation Dossiers', hint: 'Generate, preview, and download formal engineering audit reports' },
    ],
  },
];

interface SidebarProps {
  activeWorkspace: WorkspaceId;
  onSelectWorkspace: (workspace: WorkspaceId) => void;
  collapsed: boolean;
}

export const Sidebar: React.FC<SidebarProps> = ({
  activeWorkspace,
  onSelectWorkspace,
  collapsed,
}) => {
  const theme = useTheme();
  const isDark = theme.palette.mode === 'dark';

  return (
    <Box
      sx={{
        width: collapsed ? 74 : 252,
        flexShrink: 0,
        bgcolor: isDark ? '#0f172a' : '#ffffff',
        borderRight: `1px solid ${theme.palette.divider}`,
        height: 'calc(100vh - 68px)',
        display: 'flex',
        flexDirection: 'column',
        transition: 'width 0.2s ease',
        overflowX: 'hidden',
      }}
    >
      {!collapsed && (
        <Box sx={{ px: 2.25, pt: 2.25, pb: 1 }}>
          <Typography
            variant="overline"
            sx={{ color: 'text.secondary', fontWeight: 800, letterSpacing: 1.2, fontSize: '0.7rem' }}
          >
            WORKSPACES
          </Typography>
        </Box>
      )}

      <List sx={{ px: 1.25, py: 1, flex: 1, overflowY: 'auto' }}>
        {WORKSPACES.map((ws) => {
          const isActive = activeWorkspace === ws.id;
          const button = (
            <ListItemButton
              key={ws.id}
              onClick={() => onSelectWorkspace(ws.id)}
              sx={{
                borderRadius: 2,
                mb: 0.75,
                py: collapsed ? 1.4 : 1.2,
                px: collapsed ? 1.5 : 1.5,
                justifyContent: collapsed ? 'center' : 'flex-start',
                bgcolor: isActive
                  ? isDark
                    ? 'rgba(34, 211, 238, 0.14)'
                    : 'rgba(2, 132, 199, 0.12)'
                  : 'transparent',
                color: isActive ? 'primary.main' : 'text.secondary',
                border: 1,
                borderColor: isActive
                  ? isDark
                    ? 'rgba(34, 211, 238, 0.4)'
                    : 'rgba(2, 132, 199, 0.35)'
                  : 'transparent',
                '&:hover': {
                  bgcolor: isActive
                    ? isDark
                      ? 'rgba(34, 211, 238, 0.2)'
                      : 'rgba(2, 132, 199, 0.16)'
                    : isDark
                      ? 'rgba(255, 255, 255, 0.06)'
                      : 'rgba(15, 23, 42, 0.05)',
                  color: isActive ? 'primary.main' : 'text.primary',
                },
              }}
            >
              <ListItemIcon
                sx={{
                  minWidth: collapsed ? 0 : 36,
                  color: 'inherit',
                  justifyContent: 'center',
                }}
              >
                {ws.icon}
              </ListItemIcon>
              {!collapsed && (
                <ListItemText
                  primary={ws.label}
                  secondary={ws.shortDesc}
                  primaryTypographyProps={{
                    fontSize: '0.88rem',
                    fontWeight: isActive ? 700 : 600,
                    color: isActive ? 'primary.main' : 'text.primary',
                  }}
                  secondaryTypographyProps={{
                    fontSize: '0.72rem',
                    color: 'text.secondary',
                    noWrap: true,
                  }}
                />
              )}
            </ListItemButton>
          );

          return collapsed ? (
            <Tooltip key={ws.id} title={`${ws.label} — ${ws.shortDesc}`} placement="right" arrow>
              {button}
            </Tooltip>
          ) : (
            button
          );
        })}
      </List>

      {/* Footer Status */}
      <Box
        sx={{
          mt: 'auto',
          p: collapsed ? 1.25 : 2,
          borderTop: `1px solid ${theme.palette.divider}`,
          bgcolor: isDark ? '#0b1222' : '#f8fafc',
          textAlign: collapsed ? 'center' : 'left',
        }}
      >
        {collapsed ? (
          <Tooltip title="OpenRaceStack v2.0 • 20 Hz CTRV + ESKF Active" placement="right">
            <Box
              sx={{
                width: 10,
                height: 10,
                borderRadius: '50%',
                bgcolor: 'success.main',
                mx: 'auto',
                boxShadow: `0 0 8px ${theme.palette.success.main}`,
              }}
            />
          </Tooltip>
        ) : (
          <>
            <Box sx={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', mb: 0.75 }}>
              <Typography variant="caption" sx={{ color: 'text.primary', fontWeight: 700 }}>
                OpenRaceStack v2.0
              </Typography>
              <Chip
                label="READY"
                size="small"
                sx={{
                  height: 18,
                  fontSize: '0.62rem',
                  fontWeight: 800,
                  bgcolor: `${theme.palette.success.main}22`,
                  color: 'success.main',
                }}
              />
            </Box>
            <Typography
              variant="caption"
              sx={{ color: 'text.secondary', display: 'flex', alignItems: 'center', gap: 0.75, fontSize: '0.73rem' }}
            >
              <Box
                sx={{
                  width: 7,
                  height: 7,
                  borderRadius: '50%',
                  bgcolor: 'success.main',
                  flexShrink: 0,
                }}
              />
              20 Hz Dual EKF / ESKF Stack
            </Typography>
          </>
        )}
      </Box>
    </Box>
  );
};
