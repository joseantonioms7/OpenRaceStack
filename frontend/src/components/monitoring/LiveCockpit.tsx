import React, { useState, useEffect } from 'react';
import { Box, Grid, Paper, Typography, LinearProgress, Button, Chip, Divider } from '@mui/material';
import { useTheme } from '@mui/material/styles';
import {
  Gauge,
  Activity,
  ShieldCheck,
  Compass,
  Car,
  AlertTriangle,
  FileCheck2,
  Cpu,
} from 'lucide-react';
import { TelemetryFrame, CircuitDetail } from '../../types';
import { MetricCard } from '../common/MetricCard';
import { TrackVisualizer } from './TrackVisualizer';
import type { WorkspaceId } from '../common/Sidebar';
import { api } from '../../api/client';
import {
  ResponsiveContainer,
  LineChart,
  Line,
  XAxis,
  YAxis,
  CartesianGrid,
  Tooltip,
  Legend,
} from 'recharts';

interface LiveCockpitProps {
  currentFrame: TelemetryFrame | null;
  onNavigate?: (workspace: WorkspaceId, tab?: string) => void;
}

export const LiveCockpit: React.FC<LiveCockpitProps> = ({ currentFrame, onNavigate }) => {
  const theme = useTheme();
  const isDark = theme.palette.mode === 'dark';

  const [circuitDetail, setCircuitDetail] = useState<CircuitDetail | null>(null);
  const [historyTrail, setHistoryTrail] = useState<[number, number][]>([]);
  const [chartData, setChartData] = useState<any[]>([]);

  // Load circuit geometry when circuit changes
  useEffect(() => {
    const trackName = currentFrame?.circuit || 'Monza';
    setHistoryTrail([]);
    api.getCircuitDetail(trackName)
      .then(setCircuitDetail)
      .catch((e) => console.warn('Could not load circuit detail', e));
  }, [currentFrame?.circuit]);

  // Append history trail and rolling chart
  useEffect(() => {
    if (!currentFrame) return;

    setHistoryTrail((prev) => {
      const next = [...prev, [currentFrame.pose.x, currentFrame.pose.y] as [number, number]];
      return next.length > 260 ? next.slice(-260) : next;
    });

    setChartData((prev) => {
      const item = {
        time: `${currentFrame.timestamp.toFixed(1)}s`,
        speed: Number(currentFrame.dynamics.speed_kph.toFixed(1)),
        target_speed: Math.round((currentFrame.actuation.target_velocity_mps || 0) * 3.6),
        cte: Number(Math.abs(currentFrame.actuation.cross_track_error_m).toFixed(3)),
      };
      const next = [...prev, item];
      return next.length > 35 ? next.slice(-35) : next;
    });
  }, [currentFrame]);

  const speedKph = currentFrame?.dynamics.speed_kph || 0;
  const targetKph = (currentFrame?.actuation.target_velocity_mps || 0) * 3.6;
  const cte = currentFrame?.actuation.cross_track_error_m || 0;
  const posError = currentFrame?.dynamics.position_error_m || 0;
  const confidence = Math.round((currentFrame?.diagnostics.overall_confidence || 0.95) * 100);
  const steerDeg = currentFrame?.actuation.steering_angle_deg || 0;
  const accel = currentFrame?.actuation.acceleration_mps2 || 0;
  const latG = currentFrame?.dynamics.lat_accel_g || 0;
  const solveMs = currentFrame?.actuation.solve_time_ms || 0;
  const activeCtrl = (currentFrame?.active_controller || 'mpc').toUpperCase().replace('_', ' ');

  const panelSubtleBg = isDark ? '#0e1626' : '#f8fafc';

  return (
    <Box sx={{ p: 3, display: 'flex', flexDirection: 'column', gap: 2.5 }}>
      {/* Quick Action Bar */}
      {onNavigate && (
        <Box sx={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', flexWrap: 'wrap', gap: 1 }}>
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, flexWrap: 'wrap' }}>
            <Chip
              icon={<Cpu size={14} />}
              label={`Active Controller: ${activeCtrl}`}
              color="primary"
              variant="filled"
              size="small"
              sx={{ fontWeight: 700 }}
            />
            {currentFrame?.estop_active && (
              <Chip label="EMERGENCY STOP ACTIVE" color="error" size="small" sx={{ fontWeight: 800 }} />
            )}
          </Box>
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, flexWrap: 'wrap' }}>
            <Button
              size="small"
              variant="outlined"
              startIcon={<Car size={15} />}
              onClick={() => onNavigate('fleet', 'vehicles')}
            >
              Manage Fleet
            </Button>
            <Button
              size="small"
              variant="outlined"
              color="warning"
              startIcon={<AlertTriangle size={15} />}
              onClick={() => onNavigate('testing', 'sensors')}
            >
              Inject Sensor Fault
            </Button>
            <Button
              size="small"
              variant="contained"
              startIcon={<FileCheck2 size={15} />}
              onClick={() => onNavigate('validation', 'kpis')}
            >
              ISO 21448 Scorecard
            </Button>
          </Box>
        </Box>
      )}

      {/* 1. Primary KPI Metrics Row */}
      <Grid container spacing={2}>
        <Grid item xs={12} sm={6} md={3}>
          <MetricCard
            title="Vehicle Speed"
            value={speedKph.toFixed(1)}
            unit="km/h"
            subtitle={`Target profile: ${targetKph.toFixed(1)} km/h`}
            tooltip="Current fused longitudinal speed compared against the controller's target velocity."
            status="info"
            icon={<Gauge size={20} />}
          />
        </Grid>
        <Grid item xs={12} sm={6} md={3}>
          <MetricCard
            title="Cross-Track Error"
            value={Math.abs(cte).toFixed(3)}
            unit="m"
            subtitle="Lateral distance from raceline"
            tooltip="Perpendicular Frenet offset (e_y) from the reference path. ISO threshold <= 0.60 m."
            status={Math.abs(cte) < 0.35 ? 'nominal' : Math.abs(cte) < 0.6 ? 'warning' : 'critical'}
            icon={<Activity size={20} />}
          />
        </Grid>
        <Grid item xs={12} sm={6} md={3}>
          <MetricCard
            title="Localization Error"
            value={posError.toFixed(3)}
            unit="m"
            subtitle="Dual-stack EKF / ESKF accuracy"
            tooltip="Euclidean distance between estimated vehicle pose and proving ground reference."
            status={posError < 0.35 ? 'nominal' : posError < 0.6 ? 'warning' : 'critical'}
            icon={<Compass size={20} />}
          />
        </Grid>
        <Grid item xs={12} sm={6} md={3}>
          <MetricCard
            title="Fusion Confidence"
            value={confidence}
            unit="%"
            subtitle={`Primary source: ${(currentFrame?.diagnostics.active_primary_source || 'GNSS').toUpperCase()}`}
            tooltip="Overall sensor fusion integrity score derived from Chi-squared NIS innovation gating."
            status={confidence >= 85 ? 'nominal' : confidence >= 65 ? 'warning' : 'critical'}
            icon={<ShieldCheck size={20} />}
          />
        </Grid>
      </Grid>

      {/* 2. Main 2D Proving Ground Map + Live Actuation Panel */}
      <Grid container spacing={2.5}>
        <Grid item xs={12} lg={8}>
          <Paper sx={{ p: 2.25, borderRadius: 2.5 }}>
            <Box sx={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', mb: 1.5, flexWrap: 'wrap', gap: 1 }}>
              <Box>
                <Typography variant="subtitle1" sx={{ fontWeight: 700, color: 'text.primary' }}>
                  Proving Ground Live Trajectory Map
                </Typography>
                <Typography variant="caption" sx={{ color: 'text.secondary' }}>
                  Real-time vehicle pose, raceline preview, and lookahead waypoints (use Full Track / Follow Car in top right)
                </Typography>
              </Box>
              <Chip label="20 Hz STREAM" size="small" color="primary" variant="outlined" sx={{ fontWeight: 700 }} />
            </Box>
            <TrackVisualizer
              currentFrame={currentFrame}
              circuitDetail={circuitDetail}
              historyTrail={historyTrail}
            />
          </Paper>
        </Grid>

        {/* Live Actuation & Corridor Panel */}
        <Grid item xs={12} lg={4}>
          <Paper sx={{ p: 2.5, borderRadius: 2.5, height: '100%', display: 'flex', flexDirection: 'column', gap: 2 }}>
            <Box>
              <Typography variant="subtitle1" sx={{ fontWeight: 700, color: 'text.primary' }}>
                Actuation & Corridor Safety
              </Typography>
              <Typography variant="caption" sx={{ color: 'text.secondary' }}>
                Live commands emitted by {activeCtrl}
              </Typography>
            </Box>

            {/* Steering Angle Visual Bar */}
            <Box sx={{ bgcolor: panelSubtleBg, p: 2, borderRadius: 2, border: `1px solid ${theme.palette.divider}` }}>
              <Box sx={{ display: 'flex', justifyContent: 'space-between', mb: 1 }}>
                <Typography variant="caption" sx={{ color: 'text.secondary', fontWeight: 700 }}>
                  STEERING COMMAND (δ)
                </Typography>
                <Typography variant="body2" sx={{ color: 'primary.main', fontWeight: 800, fontFamily: 'monospace' }}>
                  {steerDeg >= 0 ? `+${steerDeg.toFixed(2)}°` : `${steerDeg.toFixed(2)}°`}
                </Typography>
              </Box>
              <LinearProgress
                variant="determinate"
                value={Math.min(100, Math.max(0, (steerDeg + 24) * (100 / 48)))}
                sx={{
                  height: 10,
                  borderRadius: 5,
                  bgcolor: isDark ? '#1e293b' : '#e2e8f0',
                  '& .MuiLinearProgress-bar': { bgcolor: 'primary.main', borderRadius: 5 },
                }}
              />
              <Box sx={{ display: 'flex', justifyContent: 'space-between', mt: 0.6 }}>
                <Typography variant="caption" sx={{ color: 'text.secondary' }}>-24° Right</Typography>
                <Typography variant="caption" sx={{ color: 'text.secondary', fontWeight: 700 }}>0° Center</Typography>
                <Typography variant="caption" sx={{ color: 'text.secondary' }}>+24° Left</Typography>
              </Box>
            </Box>

            {/* Throttle / Brake & Solver Timing */}
            <Box sx={{ bgcolor: panelSubtleBg, p: 2, borderRadius: 2, border: `1px solid ${theme.palette.divider}`, display: 'flex', flexDirection: 'column', gap: 1.25 }}>
              <Box sx={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                <Typography variant="caption" sx={{ color: 'text.secondary', fontWeight: 700 }}>
                  LONGITUDINAL ACCEL (aₓ)
                </Typography>
                <Typography
                  variant="body2"
                  sx={{
                    color: accel >= 0 ? 'success.main' : 'error.main',
                    fontWeight: 800,
                    fontFamily: 'monospace',
                  }}
                >
                  {accel >= 0 ? `+${accel.toFixed(2)}` : accel.toFixed(2)} m/s²
                </Typography>
              </Box>

              <Box sx={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                <Typography variant="caption" sx={{ color: 'text.secondary', fontWeight: 700 }}>
                  LATERAL G-LOAD (aᵧ)
                </Typography>
                <Typography variant="body2" sx={{ color: 'warning.main', fontWeight: 800, fontFamily: 'monospace' }}>
                  {latG.toFixed(2)} G
                </Typography>
              </Box>

              <Divider />

              <Box sx={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                <Typography variant="caption" sx={{ color: 'text.secondary', fontWeight: 700 }}>
                  CONTROLLER SOLVE LATENCY
                </Typography>
                <Chip
                  size="small"
                  label={`${solveMs.toFixed(2)} ms`}
                  color={solveMs < 5.0 ? 'success' : 'warning'}
                  sx={{ fontFamily: 'monospace', fontWeight: 800, height: 22 }}
                />
              </Box>
            </Box>

            {/* Frenet Track Boundary Clearance */}
            <Box sx={{ bgcolor: panelSubtleBg, p: 2, borderRadius: 2, border: `1px solid ${theme.palette.divider}` }}>
              <Typography variant="caption" sx={{ color: 'text.secondary', fontWeight: 700, display: 'block', mb: 1.25 }}>
                TRACK CORRIDOR CLEARANCE
              </Typography>
              <Grid container spacing={1.5}>
                <Grid item xs={6}>
                  <Box sx={{ p: 1.25, borderRadius: 1.5, bgcolor: 'background.paper', border: `1px solid ${theme.palette.divider}`, textAlign: 'center' }}>
                    <Typography variant="caption" sx={{ color: 'text.secondary', display: 'block' }}>Left Wall</Typography>
                    <Typography variant="h6" sx={{ color: 'primary.main', fontWeight: 800, fontFamily: 'monospace' }}>
                      {(currentFrame?.frenet.margin_left_m ?? 2.5).toFixed(2)} m
                    </Typography>
                  </Box>
                </Grid>
                <Grid item xs={6}>
                  <Box sx={{ p: 1.25, borderRadius: 1.5, bgcolor: 'background.paper', border: `1px solid ${theme.palette.divider}`, textAlign: 'center' }}>
                    <Typography variant="caption" sx={{ color: 'text.secondary', display: 'block' }}>Right Wall</Typography>
                    <Typography variant="h6" sx={{ color: 'primary.main', fontWeight: 800, fontFamily: 'monospace' }}>
                      {(currentFrame?.frenet.margin_right_m ?? 2.5).toFixed(2)} m
                    </Typography>
                  </Box>
                </Grid>
              </Grid>
              <Box sx={{ display: 'flex', justifyContent: 'space-between', mt: 1.25 }}>
                <Typography variant="caption" sx={{ color: 'text.secondary', fontWeight: 600 }}>
                  Station (s): {(currentFrame?.frenet.station_m ?? 0).toFixed(1)} m
                </Typography>
                <Typography variant="caption" sx={{ color: 'text.secondary', fontWeight: 600 }}>
                  Lap #{currentFrame?.frenet.lap ?? 1}
                </Typography>
              </Box>
            </Box>
          </Paper>
        </Grid>
      </Grid>

      {/* 3. Rolling Speed & Tracking Chart */}
      <Paper sx={{ p: 2.5, borderRadius: 2.5 }}>
        <Box sx={{ mb: 1.5 }}>
          <Typography variant="subtitle1" sx={{ fontWeight: 700, color: 'text.primary' }}>
            Live Speed Profile & Lateral Tracking Error
          </Typography>
          <Typography variant="caption" sx={{ color: 'text.secondary' }}>
            Compare actual speed vs. target speed alongside real-time cross-track error convergence
          </Typography>
        </Box>
        <Box sx={{ width: '100%', height: 230 }}>
          <ResponsiveContainer width="100%" height="100%">
            <LineChart data={chartData}>
              <CartesianGrid strokeDasharray="3 3" stroke={theme.palette.divider} />
              <XAxis dataKey="time" stroke={theme.palette.text.secondary} tick={{ fontSize: 11 }} />
              <YAxis yAxisId="left" stroke={theme.palette.primary.main} tick={{ fontSize: 11 }} />
              <YAxis yAxisId="right" orientation="right" stroke={theme.palette.error.main} tick={{ fontSize: 11 }} />
              <Tooltip
                contentStyle={{
                  backgroundColor: theme.palette.background.paper,
                  borderColor: theme.palette.divider,
                  borderRadius: 8,
                  color: theme.palette.text.primary,
                }}
              />
              <Legend wrapperStyle={{ fontSize: '0.8rem' }} />
              <Line yAxisId="left" type="monotone" dataKey="speed" name="Actual Speed (km/h)" stroke={theme.palette.primary.main} strokeWidth={2.5} dot={false} />
              <Line yAxisId="left" type="monotone" dataKey="target_speed" name="Target Speed (km/h)" stroke={theme.palette.secondary.main} strokeWidth={1.8} strokeDasharray="5 5" dot={false} />
              <Line yAxisId="right" type="monotone" dataKey="cte" name="Cross-Track Error (m)" stroke={theme.palette.error.main} strokeWidth={2} dot={false} />
            </LineChart>
          </ResponsiveContainer>
        </Box>
      </Paper>
    </Box>
  );
};
