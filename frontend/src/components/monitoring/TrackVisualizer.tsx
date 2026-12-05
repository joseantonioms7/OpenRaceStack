import React, { useRef, useEffect, useState } from 'react';
import { Box, Typography, ToggleButtonGroup, ToggleButton, Chip } from '@mui/material';
import { useTheme } from '@mui/material/styles';
import { Crosshair, Maximize2 } from 'lucide-react';
import { TelemetryFrame, CircuitDetail } from '../../types';

interface TrackVisualizerProps {
  currentFrame: TelemetryFrame | null;
  circuitDetail: CircuitDetail | null;
  historyTrail: [number, number][];
}

export const TrackVisualizer: React.FC<TrackVisualizerProps> = ({
  currentFrame,
  circuitDetail,
  historyTrail,
}) => {
  const theme = useTheme();
  const isDark = theme.palette.mode === 'dark';
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const [cameraMode, setCameraMode] = useState<'overview' | 'follow'>('overview');

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const width = canvas.width;
    const height = canvas.height;

    // 1. Background & Grid
    ctx.fillStyle = isDark ? '#090e1a' : '#f8fafc';
    ctx.fillRect(0, 0, width, height);

    ctx.strokeStyle = isDark ? '#182438' : '#e2e8f0';
    ctx.lineWidth = 1;
    const gridSize = 40;
    for (let x = 0; x < width; x += gridSize) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, height);
      ctx.stroke();
    }
    for (let y = 0; y < height; y += gridSize) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(width, y);
      ctx.stroke();
    }

    const clPoints = circuitDetail?.centerline_preview || [];
    const rlPoints = circuitDetail?.raceline_preview || [];

    // 2. Viewport Transform (Full Track vs Follow Vehicle Zoom)
    let minX = -100, maxX = 100, minY = -100, maxY = 100;
    if (cameraMode === 'follow' && currentFrame?.pose) {
      const zoomSpan = 90;
      minX = currentFrame.pose.x - zoomSpan;
      maxX = currentFrame.pose.x + zoomSpan;
      minY = currentFrame.pose.y - zoomSpan * (height / width);
      maxY = currentFrame.pose.y + zoomSpan * (height / width);
    } else if (clPoints.length > 0) {
      minX = Math.min(...clPoints.map((p) => p[0]));
      maxX = Math.max(...clPoints.map((p) => p[0]));
      minY = Math.min(...clPoints.map((p) => p[1]));
      maxY = Math.max(...clPoints.map((p) => p[1]));
    } else if (historyTrail.length > 0) {
      minX = Math.min(...historyTrail.map((p) => p[0]));
      maxX = Math.max(...historyTrail.map((p) => p[0]));
      minY = Math.min(...historyTrail.map((p) => p[1]));
      maxY = Math.max(...historyTrail.map((p) => p[1]));
    }

    const pad = 42;
    const spanX = Math.max(1, maxX - minX);
    const spanY = Math.max(1, maxY - minY);
    const scale = Math.min((width - pad * 2) / spanX, (height - pad * 2) / spanY);
    const offsetX = (width - spanX * scale) / 2;
    const offsetY = (height - spanY * scale) / 2;

    const toCanvas = (wx: number, wy: number): [number, number] => {
      const cx = offsetX + (wx - minX) * scale;
      const cy = height - (offsetY + (wy - minY) * scale);
      return [cx, cy];
    };

    // 3. Draw Track Asphalt Corridor
    if (clPoints.length > 1) {
      ctx.strokeStyle = isDark ? '#273549' : '#cbd5e1';
      ctx.lineWidth = cameraMode === 'follow' ? 18 : 10;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.beginPath();
      const [startCx, startCy] = toCanvas(clPoints[0][0], clPoints[0][1]);
      ctx.moveTo(startCx, startCy);
      for (let i = 1; i < clPoints.length; i++) {
        const [cpx, cpy] = toCanvas(clPoints[i][0], clPoints[i][1]);
        ctx.lineTo(cpx, cpy);
      }
      ctx.closePath();
      ctx.stroke();

      // Subtle inner centerline
      ctx.strokeStyle = isDark ? '#475569' : '#94a3b8';
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }

    // 4. Draw Optimal Raceline
    if (rlPoints.length > 1) {
      ctx.strokeStyle = isDark ? '#22d3ee' : '#0284c7';
      ctx.lineWidth = 2.5;
      ctx.setLineDash([7, 5]);
      ctx.beginPath();
      const [rStartCx, rStartCy] = toCanvas(rlPoints[0][0], rlPoints[0][1]);
      ctx.moveTo(rStartCx, rStartCy);
      for (let i = 1; i < rlPoints.length; i++) {
        const [cpx, cpy] = toCanvas(rlPoints[i][0], rlPoints[i][1]);
        ctx.lineTo(cpx, cpy);
      }
      ctx.closePath();
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // 5. Draw Driven History Trail
    if (historyTrail.length > 1) {
      ctx.strokeStyle = isDark ? '#60a5fa' : '#2563eb';
      ctx.lineWidth = 3;
      ctx.beginPath();
      const [hStartCx, hStartCy] = toCanvas(historyTrail[0][0], historyTrail[0][1]);
      ctx.moveTo(hStartCx, hStartCy);
      for (let i = 1; i < historyTrail.length; i++) {
        const [cpx, cpy] = toCanvas(historyTrail[i][0], historyTrail[i][1]);
        ctx.lineTo(cpx, cpy);
      }
      ctx.stroke();
    }

    // 6. Draw Controller Lookahead Horizon
    if (currentFrame?.lookahead_waypoints && currentFrame.lookahead_waypoints.length > 0) {
      ctx.fillStyle = isDark ? '#fbbf24' : '#d97706';
      currentFrame.lookahead_waypoints.forEach((pt, idx) => {
        const [lx, ly] = toCanvas(pt[0], pt[1]);
        ctx.beginPath();
        ctx.arc(lx, ly, idx === 0 ? 4.5 : 3, 0, 2 * Math.PI);
        ctx.fill();
      });
    }

    // 7. Draw Ego Vehicle Pose
    if (currentFrame?.pose) {
      const [vx, vy] = toCanvas(currentFrame.pose.x, currentFrame.pose.y);
      const theta = currentFrame.pose.theta_rad;

      ctx.save();
      ctx.translate(vx, vy);
      ctx.rotate(-theta);

      const bodyColor = currentFrame.estop_active ? '#ef4444' : '#10b981';

      // Outer pulse ring
      ctx.strokeStyle = bodyColor;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(0, 0, 18, 0, 2 * Math.PI);
      ctx.stroke();

      // Vehicle chassis
      ctx.fillStyle = bodyColor;
      ctx.shadowColor = bodyColor;
      ctx.shadowBlur = isDark ? 16 : 6;
      ctx.fillRect(-13, -7, 26, 14);

      // Nose direction arrow
      ctx.shadowBlur = 0;
      ctx.fillStyle = '#ffffff';
      ctx.beginPath();
      ctx.moveTo(13, 0);
      ctx.lineTo(5, -5);
      ctx.lineTo(5, 5);
      ctx.closePath();
      ctx.fill();

      ctx.restore();
    }
  }, [currentFrame, circuitDetail, historyTrail, isDark, cameraMode]);

  const overlayBg = isDark ? 'rgba(15, 23, 42, 0.88)' : 'rgba(255, 255, 255, 0.92)';

  return (
    <Box
      sx={{
        position: 'relative',
        width: '100%',
        height: '100%',
        minHeight: 440,
        bgcolor: isDark ? '#090e1a' : '#f8fafc',
        borderRadius: 2,
        overflow: 'hidden',
        border: `1px solid ${theme.palette.divider}`,
      }}
    >
      <canvas ref={canvasRef} width={860} height={500} style={{ width: '100%', height: '100%', display: 'block' }} />

      {/* Top-Right Camera Mode Switch */}
      <Box
        sx={{
          position: 'absolute',
          top: 12,
          right: 12,
          bgcolor: overlayBg,
          backdropFilter: 'blur(8px)',
          borderRadius: 1.5,
          border: `1px solid ${theme.palette.divider}`,
          p: 0.4,
        }}
      >
        <ToggleButtonGroup
          size="small"
          exclusive
          value={cameraMode}
          onChange={(_, val) => val && setCameraMode(val)}
        >
          <ToggleButton value="overview" sx={{ px: 1.25, py: 0.4, fontSize: '0.73rem', gap: 0.6 }}>
            <Maximize2 size={13} /> Full Track
          </ToggleButton>
          <ToggleButton value="follow" sx={{ px: 1.25, py: 0.4, fontSize: '0.73rem', gap: 0.6 }}>
            <Crosshair size={13} /> Follow Car
          </ToggleButton>
        </ToggleButtonGroup>
      </Box>

      {/* Top-Left Map Legend */}
      <Box
        sx={{
          position: 'absolute',
          top: 12,
          left: 12,
          display: 'flex',
          gap: 0.75,
          flexWrap: 'wrap',
        }}
      >
        <Chip
          size="small"
          label="Ego Car"
          sx={{
            height: 24,
            fontSize: '0.7rem',
            fontWeight: 700,
            bgcolor: overlayBg,
            border: `1px solid ${theme.palette.success.main}`,
            color: 'success.main',
          }}
        />
        <Chip
          size="small"
          label="Raceline"
          sx={{
            height: 24,
            fontSize: '0.7rem',
            fontWeight: 700,
            bgcolor: overlayBg,
            border: `1px solid ${theme.palette.primary.main}`,
            color: 'primary.main',
          }}
        />
        <Chip
          size="small"
          label="Lookahead"
          sx={{
            height: 24,
            fontSize: '0.7rem',
            fontWeight: 700,
            bgcolor: overlayBg,
            border: `1px solid ${theme.palette.warning.main}`,
            color: 'warning.main',
          }}
        />
      </Box>

      {/* Bottom-Left Live Pose Overlay */}
      <Box
        sx={{
          position: 'absolute',
          bottom: 12,
          left: 12,
          bgcolor: overlayBg,
          backdropFilter: 'blur(8px)',
          px: 1.75,
          py: 1.1,
          borderRadius: 1.5,
          border: `1px solid ${theme.palette.divider}`,
        }}
      >
        <Typography variant="caption" sx={{ color: 'primary.main', fontWeight: 800, display: 'block', letterSpacing: 0.5 }}>
          CIRCUIT: {(circuitDetail?.name || currentFrame?.circuit || 'MONZA').toUpperCase()} • LAP {currentFrame?.frenet.lap || 1}
        </Typography>
        <Typography variant="caption" sx={{ color: 'text.secondary', fontFamily: 'monospace', fontWeight: 600 }}>
          X: {currentFrame ? currentFrame.pose.x.toFixed(1) : '0.0'} m | Y: {currentFrame ? currentFrame.pose.y.toFixed(1) : '0.0'} m | Heading: {currentFrame ? currentFrame.pose.theta_deg.toFixed(1) : '0.0'}°
        </Typography>
      </Box>
    </Box>
  );
};
