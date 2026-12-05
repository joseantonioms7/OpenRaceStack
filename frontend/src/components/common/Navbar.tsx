import React, { useState, useEffect } from 'react';
import {
  AppBar,
  Toolbar,
  Typography,
  Box,
  Button,
  Chip,
  IconButton,
  Tooltip,
  Select,
  MenuItem,
  FormControl,
} from '@mui/material';
import type { SelectChangeEvent, PaletteMode } from '@mui/material';
import { useTheme } from '@mui/material/styles';
import {
  ShieldAlert,
  Activity,
  Wifi,
  WifiOff,
  Car,
  MapPin,
  Cpu,
  Play,
  Pause,
  Sun,
  Moon,
  PanelLeftClose,
  PanelLeftOpen,
} from 'lucide-react';
import { TelemetryFrame, CircuitSummary, Vehicle, ControllerOption } from '../../types';
import { telemetryWs } from '../../api/websocket';
import { api } from '../../api/client';

interface NavbarProps {
  currentFrame: TelemetryFrame | null;
  colorMode: PaletteMode;
  onToggleColorMode: () => void;
  sidebarCollapsed: boolean;
  onToggleSidebar: () => void;
  onNotify: (message: string, severity?: 'success' | 'info' | 'warning' | 'error') => void;
}

const DEFAULT_CONTROLLERS: ControllerOption[] = [
  { id: 'mpc', name: 'Kinematic MPC', category: 'Optimal' },
  { id: 'frenet_mpc', name: 'Frenet MPC (QP)', category: 'Optimal' },
  { id: 'adaptive_mpc', name: 'Adaptive MPC', category: 'Adaptive' },
  { id: 'nmpc', name: 'Nonlinear MPC', category: 'Optimal' },
  { id: 'lqr', name: 'LQR (Riccati)', category: 'State-Space' },
  { id: 'stanley', name: 'Stanley', category: 'Geometric' },
  { id: 'pure_pursuit', name: 'Pure Pursuit', category: 'Geometric' },
  { id: 'pid', name: 'PID + FF', category: 'Classical' },
];

export const Navbar: React.FC<NavbarProps> = ({
  currentFrame,
  colorMode,
  onToggleColorMode,
  sidebarCollapsed,
  onToggleSidebar,
  onNotify,
}) => {
  const theme = useTheme();
  const isDark = theme.palette.mode === 'dark';

  const [wsConnected, setWsConnected] = useState(false);
  const [estopLoading, setEstopLoading] = useState(false);
  const [simPaused, setSimPaused] = useState(false);
  const [circuits, setCircuits] = useState<CircuitSummary[]>([]);
  const [vehicles, setVehicles] = useState<Vehicle[]>([]);
  const [controllers, setControllers] = useState<ControllerOption[]>(DEFAULT_CONTROLLERS);
  const [selectedTrack, setSelectedTrack] = useState<string>('Monza');
  const [selectedVehicle, setSelectedVehicle] = useState<string>('apex-f1tenth-01');
  const [selectedController, setSelectedController] = useState<string>('mpc');

  useEffect(() => {
    return telemetryWs.subscribeStatus((status) => setWsConnected(status));
  }, []);

  // Load interactive dropdown catalogs once
  useEffect(() => {
    api.getCircuits().then(setCircuits).catch(() => {});
    api.getVehicles().then(setVehicles).catch(() => {});
    api.getControllers()
      .then((data) => {
        if (data.controllers?.length) setControllers(data.controllers);
        if (data.active_controller) setSelectedController(data.active_controller);
        setSimPaused(Boolean(data.is_paused));
      })
      .catch(() => {});
  }, []);

  // Sync live state from incoming telemetry frames
  useEffect(() => {
    if (!currentFrame) return;
    if (currentFrame.circuit) setSelectedTrack(currentFrame.circuit);
    if (currentFrame.vehicle_id) setSelectedVehicle(currentFrame.vehicle_id);
    if (currentFrame.active_controller) setSelectedController(currentFrame.active_controller);
    if (typeof currentFrame.is_paused === 'boolean') setSimPaused(currentFrame.is_paused);
  }, [currentFrame?.circuit, currentFrame?.vehicle_id, currentFrame?.active_controller, currentFrame?.is_paused]);

  const handleTrackChange = async (e: SelectChangeEvent<string>) => {
    const track = e.target.value;
    setSelectedTrack(track);
    try {
      await api.selectCircuit(track);
      onNotify(`Switched active circuit to ${track}`, 'success');
    } catch {
      onNotify(`Failed to switch circuit to ${track}`, 'error');
    }
  };

  const handleVehicleChange = async (e: SelectChangeEvent<string>) => {
    const vehId = e.target.value;
    setSelectedVehicle(vehId);
    try {
      await api.selectVehicle(vehId);
      const label = vehicles.find((v) => v.id === vehId)?.name || vehId;
      onNotify(`Active vehicle set to ${label}`, 'success');
    } catch {
      onNotify(`Failed to switch vehicle`, 'error');
    }
  };

  const handleControllerChange = async (e: SelectChangeEvent<string>) => {
    const ctrlId = e.target.value;
    setSelectedController(ctrlId);
    try {
      await api.selectController(ctrlId);
      const label = controllers.find((c) => c.id === ctrlId)?.name || ctrlId;
      onNotify(`Controller switched to ${label}`, 'info');
    } catch {
      onNotify(`Failed to switch controller`, 'error');
    }
  };

  const handleTogglePause = async () => {
    const nextAction = simPaused ? 'resume' : 'pause';
    try {
      const res = await api.controlSimulation(nextAction);
      setSimPaused(res.is_paused);
      onNotify(res.is_paused ? 'Simulation paused' : 'Simulation resumed at 20 Hz', 'info');
    } catch {
      onNotify('Could not toggle simulation state', 'warning');
    }
  };

  const handleToggleEStop = async () => {
    const nextState = !(currentFrame?.estop_active ?? false);
    setEstopLoading(true);
    try {
      await api.setEStop(nextState);
      onNotify(
        nextState ? 'EMERGENCY STOP ENGAGED — Actuators locked' : 'E-Stop released — Nominal control restored',
        nextState ? 'error' : 'success'
      );
    } catch {
      onNotify('Failed to toggle Emergency Stop', 'error');
    } finally {
      setEstopLoading(false);
    }
  };

  const isEstop = Boolean(currentFrame?.estop_active);
  const controlBg = isDark ? '#1a263f' : '#f1f5f9';
  const controlBorder = isDark ? '#334155' : '#cbd5e1';

  return (
    <AppBar position="sticky" elevation={0}>
      <Toolbar sx={{ justifyContent: 'space-between', minHeight: 68, gap: 1.5, flexWrap: 'wrap', py: 0.75 }}>
        {/* Left: Sidebar Toggle + Brand */}
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1.25 }}>
          <Tooltip title={sidebarCollapsed ? 'Expand navigation rail' : 'Collapse navigation rail'}>
            <IconButton onClick={onToggleSidebar} size="small" sx={{ color: 'text.secondary' }}>
              {sidebarCollapsed ? <PanelLeftOpen size={20} /> : <PanelLeftClose size={20} />}
            </IconButton>
          </Tooltip>

          <Box
            sx={{
              width: 36,
              height: 36,
              borderRadius: 2,
              background: 'linear-gradient(135deg, #06b6d4 0%, #2563eb 100%)',
              display: 'flex',
              alignItems: 'center',
              justifyContent: 'center',
              boxShadow: '0 0 16px rgba(6, 182, 212, 0.35)',
            }}
          >
            <Activity size={20} color="#ffffff" />
          </Box>
          <Box>
            <Typography variant="subtitle1" sx={{ fontWeight: 800, lineHeight: 1.1, letterSpacing: -0.4 }}>
              OPEN<span style={{ color: theme.palette.primary.main }}>RACE</span>STACK{' '}
              <Typography component="span" variant="caption" sx={{ fontWeight: 700, color: 'text.secondary' }}>
                v2.0
              </Typography>
            </Typography>
            <Typography variant="caption" sx={{ color: 'text.secondary', fontSize: '0.69rem', display: 'block' }}>
              ApexPathAI Mission Control
            </Typography>
          </Box>
        </Box>

        {/* Center: Quick Interactive Selectors (Track, Vehicle, Controller) */}
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1.25, flexWrap: 'wrap' }}>
          {/* Track Quick Switcher */}
          <Tooltip title="Switch proving ground circuit immediately">
            <FormControl size="small" sx={{ minWidth: 140 }}>
              <Select
                value={circuits.some((c) => c.name === selectedTrack) ? selectedTrack : ''}
                displayEmpty
                onChange={handleTrackChange}
                renderValue={(val) => (
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.75 }}>
                    <MapPin size={14} color={theme.palette.primary.main} />
                    <Typography variant="caption" sx={{ fontWeight: 700 }}>
                      {val || selectedTrack}
                    </Typography>
                  </Box>
                )}
                sx={{
                  bgcolor: controlBg,
                  height: 34,
                  fontSize: '0.8rem',
                  '& .MuiOutlinedInput-notchedOutline': { borderColor: controlBorder },
                }}
              >
                {circuits.length > 0 ? (
                  circuits.map((c) => (
                    <MenuItem key={c.name} value={c.name} sx={{ fontSize: '0.84rem' }}>
                      {c.name} ({c.country})
                    </MenuItem>
                  ))
                ) : (
                  <MenuItem value={selectedTrack}>{selectedTrack}</MenuItem>
                )}
              </Select>
            </FormControl>
          </Tooltip>

          {/* Vehicle Quick Switcher */}
          <Tooltip title="Switch vehicle platform (F1TENTH, RoboRacer, AV-21, Robotaxi)">
            <FormControl size="small" sx={{ minWidth: 165 }}>
              <Select
                value={vehicles.some((v) => v.id === selectedVehicle) ? selectedVehicle : ''}
                displayEmpty
                onChange={handleVehicleChange}
                renderValue={(val) => {
                  const found = vehicles.find((v) => v.id === val);
                  return (
                    <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.75 }}>
                      <Car size={14} color={theme.palette.secondary.main} />
                      <Typography variant="caption" sx={{ fontWeight: 700, maxWidth: 120 }} noWrap>
                        {found ? found.name.replace('Apex-', '') : val || selectedVehicle}
                      </Typography>
                    </Box>
                  );
                }}
                sx={{
                  bgcolor: controlBg,
                  height: 34,
                  fontSize: '0.8rem',
                  '& .MuiOutlinedInput-notchedOutline': { borderColor: controlBorder },
                }}
              >
                {vehicles.length > 0 ? (
                  vehicles.map((v) => (
                    <MenuItem key={v.id} value={v.id} sx={{ fontSize: '0.84rem' }}>
                      {v.name}
                    </MenuItem>
                  ))
                ) : (
                  <MenuItem value={selectedVehicle}>{selectedVehicle}</MenuItem>
                )}
              </Select>
            </FormControl>
          </Tooltip>

          {/* OpenRaceStack v2.0 Controller Switcher */}
          <Tooltip title="Switch live OpenRaceStack v2.0 tracking controller">
            <FormControl size="small" sx={{ minWidth: 165 }}>
              <Select
                value={controllers.some((c) => c.id === selectedController) ? selectedController : 'mpc'}
                onChange={handleControllerChange}
                renderValue={(val) => {
                  const found = controllers.find((c) => c.id === val);
                  return (
                    <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.75 }}>
                      <Cpu size={14} color={theme.palette.success.main} />
                      <Typography variant="caption" sx={{ fontWeight: 700 }} noWrap>
                        {found ? found.name : val}
                      </Typography>
                    </Box>
                  );
                }}
                sx={{
                  bgcolor: controlBg,
                  height: 34,
                  fontSize: '0.8rem',
                  '& .MuiOutlinedInput-notchedOutline': { borderColor: controlBorder },
                }}
              >
                {controllers.map((c) => (
                  <MenuItem key={c.id} value={c.id} sx={{ fontSize: '0.84rem', display: 'flex', justifyContent: 'space-between', gap: 2 }}>
                    <span>{c.name}</span>
                    <Typography variant="caption" color="text.secondary">{c.category}</Typography>
                  </MenuItem>
                ))}
              </Select>
            </FormControl>
          </Tooltip>
        </Box>

        {/* Right: Play/Pause, Stream Badge, Theme Toggle, E-STOP */}
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
          <Tooltip title={simPaused ? 'Resume live 20 Hz simulation' : 'Pause simulation'}>
            <Button
              size="small"
              variant="outlined"
              onClick={handleTogglePause}
              startIcon={simPaused ? <Play size={15} /> : <Pause size={15} />}
              sx={{
                height: 34,
                borderColor: controlBorder,
                color: 'text.primary',
                bgcolor: controlBg,
                px: 1.5,
              }}
            >
              {simPaused ? 'Resume' : 'Pause'}
            </Button>
          </Tooltip>

          <Tooltip title={wsConnected ? 'Receiving live 20 Hz telemetry from FastAPI backend' : 'Running local synthetic telemetry fallback'}>
            <Chip
              icon={wsConnected ? <Wifi size={14} color={theme.palette.success.main} /> : <WifiOff size={14} color={theme.palette.warning.main} />}
              label={wsConnected ? '20 Hz LIVE' : 'OFFLINE SIM'}
              size="small"
              sx={{
                height: 32,
                bgcolor: wsConnected ? `${theme.palette.success.main}18` : `${theme.palette.warning.main}18`,
                color: wsConnected ? theme.palette.success.main : theme.palette.warning.main,
                fontWeight: 800,
                border: 1,
                borderColor: wsConnected ? theme.palette.success.main : theme.palette.warning.main,
              }}
            />
          </Tooltip>

          <Tooltip title={colorMode === 'dark' ? 'Switch to High-Visibility Light Mode' : 'Switch to High-Contrast Dark Mode'}>
            <IconButton
              onClick={onToggleColorMode}
              size="small"
              sx={{
                bgcolor: controlBg,
                border: `1px solid ${controlBorder}`,
                color: 'text.primary',
                width: 34,
                height: 34,
              }}
            >
              {colorMode === 'dark' ? <Sun size={17} /> : <Moon size={17} />}
            </IconButton>
          </Tooltip>

          <Tooltip title="Immediately halt actuators and log safety event">
            <Button
              variant="contained"
              size="small"
              disabled={estopLoading}
              onClick={handleToggleEStop}
              startIcon={<ShieldAlert size={16} />}
              sx={{
                height: 34,
                bgcolor: isEstop ? '#ef4444' : '#dc2626',
                color: '#ffffff',
                fontWeight: 800,
                letterSpacing: 0.5,
                px: 1.75,
                animation: isEstop ? 'pulse 1.5s infinite' : 'none',
                '&:hover': { bgcolor: '#b91c1c' },
              }}
            >
              {isEstop ? 'RELEASE E-STOP' : 'E-STOP'}
            </Button>
          </Tooltip>
        </Box>
      </Toolbar>
    </AppBar>
  );
};
