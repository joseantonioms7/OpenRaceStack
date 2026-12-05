import React from 'react';
import { Card, CardContent, Typography, Box, Chip, Tooltip } from '@mui/material';
import { useTheme } from '@mui/material/styles';
import { Info } from 'lucide-react';

interface MetricCardProps {
  title: string;
  value: string | number;
  unit?: string;
  subtitle?: string;
  tooltip?: string;
  status?: 'nominal' | 'warning' | 'critical' | 'info';
  color?: string;
  icon?: React.ReactNode;
}

export const MetricCard: React.FC<MetricCardProps> = ({
  title,
  value,
  unit,
  subtitle,
  tooltip,
  status = 'nominal',
  color,
  icon,
}) => {
  const theme = useTheme();
  const isDark = theme.palette.mode === 'dark';

  const baseStatusConfig = {
    nominal: { color: theme.palette.success.main, label: 'NOMINAL' },
    warning: { color: theme.palette.warning.main, label: 'CAUTION' },
    critical: { color: theme.palette.error.main, label: 'ALERT' },
    info: { color: theme.palette.primary.main, label: 'LIVE' },
  }[status];

  const statusConfig = {
    color: color || baseStatusConfig.color,
    label: baseStatusConfig.label,
  };

  return (
    <Card
      sx={{
        bgcolor: 'background.paper',
        borderRadius: 2.5,
        height: '100%',
        position: 'relative',
        overflow: 'hidden',
        transition: 'transform 0.15s ease, border-color 0.15s ease',
        '&:hover': {
          borderColor: statusConfig.color,
          transform: 'translateY(-1px)',
        },
        '&::before': {
          content: '""',
          position: 'absolute',
          top: 0,
          left: 0,
          right: 0,
          height: 4,
          bgcolor: statusConfig.color,
        },
      }}
    >
      <CardContent sx={{ p: 2.25, '&:last-child': { pb: 2.25 } }}>
        <Box sx={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', mb: 1.25 }}>
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.75 }}>
            <Typography
              variant="caption"
              sx={{
                color: 'text.secondary',
                fontWeight: 700,
                letterSpacing: 0.6,
                textTransform: 'uppercase',
                fontSize: '0.73rem',
              }}
            >
              {title}
            </Typography>
            {tooltip && (
              <Tooltip title={tooltip} arrow>
                <Box component="span" sx={{ display: 'inline-flex', color: 'text.secondary', cursor: 'help' }}>
                  <Info size={13} />
                </Box>
              </Tooltip>
            )}
          </Box>
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
            <Chip
              label={statusConfig.label}
              size="small"
              sx={{
                height: 20,
                fontSize: '0.64rem',
                fontWeight: 800,
                bgcolor: isDark ? `${statusConfig.color}22` : `${statusConfig.color}18`,
                color: statusConfig.color,
                border: `1px solid ${statusConfig.color}55`,
              }}
            />
            {icon && <Box sx={{ color: statusConfig.color, display: 'flex' }}>{icon}</Box>}
          </Box>
        </Box>

        <Box sx={{ display: 'flex', alignItems: 'baseline', gap: 0.9, my: 0.75 }}>
          <Typography
            variant="h3"
            sx={{
              fontWeight: 800,
              fontFamily: '"JetBrains Mono", "Consolas", monospace',
              color: 'text.primary',
              lineHeight: 1.05,
              fontSize: { xs: '1.75rem', sm: '2.05rem' },
            }}
          >
            {value}
          </Typography>
          {unit && (
            <Typography variant="body2" sx={{ color: 'text.secondary', fontWeight: 700 }}>
              {unit}
            </Typography>
          )}
        </Box>

        {subtitle && (
          <Typography variant="caption" sx={{ color: 'text.secondary', display: 'block', mt: 0.75, fontSize: '0.78rem' }}>
            {subtitle}
          </Typography>
        )}
      </CardContent>
    </Card>
  );
};
