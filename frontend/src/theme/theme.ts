import type { PaletteMode } from '@mui/material';
import { createTheme } from '@mui/material/styles';

export const createAppTheme = (mode: PaletteMode) => {
  const isDark = mode === 'dark';

  return createTheme({
    palette: {
      mode,
      background: {
        default: isDark ? '#0a0f1c' : '#f1f5f9',
        paper: isDark ? '#131d31' : '#ffffff',
      },
      primary: {
        main: isDark ? '#22d3ee' : '#0284c7',
        light: isDark ? '#67e8f9' : '#38bdf8',
        dark: isDark ? '#0891b2' : '#0369a1',
        contrastText: isDark ? '#082f49' : '#ffffff',
      },
      secondary: {
        main: isDark ? '#60a5fa' : '#2563eb',
        light: '#93c5fd',
        dark: '#1d4ed8',
      },
      success: {
        main: isDark ? '#34d399' : '#059669',
        light: '#6ee7b7',
        dark: '#047857',
      },
      warning: {
        main: isDark ? '#fbbf24' : '#d97706',
        light: '#fde68a',
        dark: '#b45309',
      },
      error: {
        main: isDark ? '#fb7185' : '#e11d48',
        light: '#fda4af',
        dark: '#be123c',
      },
      text: {
        primary: isDark ? '#f8fafc' : '#0f172a',
        secondary: isDark ? '#cbd5e1' : '#475569',
      },
      divider: isDark ? '#263449' : '#cbd5e1',
    },
    typography: {
      fontFamily: '"Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif',
      h1: { fontWeight: 800, letterSpacing: '-0.025em' },
      h2: { fontWeight: 700, letterSpacing: '-0.025em' },
      h3: { fontWeight: 700, letterSpacing: '-0.02em' },
      h4: { fontWeight: 700, letterSpacing: '-0.015em' },
      h5: { fontWeight: 700 },
      h6: { fontWeight: 700 },
      subtitle1: { fontWeight: 600 },
      subtitle2: { fontWeight: 700 },
      button: { textTransform: 'none', fontWeight: 600 },
    },
    shape: {
      borderRadius: 10,
    },
    components: {
      MuiCssBaseline: {
        styleOverrides: `
          :root {
            --surface-canvas: ${isDark ? '#0a0f1c' : '#f1f5f9'};
            --surface-card: ${isDark ? '#131d31' : '#ffffff'};
            --surface-subtle: ${isDark ? '#1a263f' : '#f8fafc'};
            --border-color: ${isDark ? '#263449' : '#cbd5e1'};
            --text-main: ${isDark ? '#f8fafc' : '#0f172a'};
            --text-sub: ${isDark ? '#cbd5e1' : '#475569'};
            --text-dim: ${isDark ? '#94a3b8' : '#64748b'};
          }
          body {
            background-color: ${isDark ? '#0a0f1c' : '#f1f5f9'};
            color: ${isDark ? '#f8fafc' : '#0f172a'};
            transition: background-color 0.2s ease, color 0.2s ease;
          }
          @keyframes pulse {
            0% { box-shadow: 0 0 0 0 rgba(239, 68, 68, 0.7); }
            70% { box-shadow: 0 0 0 10px rgba(239, 68, 68, 0); }
            100% { box-shadow: 0 0 0 0 rgba(239, 68, 68, 0); }
          }
        `,
      },
      MuiButton: {
        styleOverrides: {
          root: {
            borderRadius: 8,
            boxShadow: 'none',
            fontWeight: 600,
            '&:hover': {
              boxShadow: 'none',
            },
          },
        },
      },
      MuiPaper: {
        styleOverrides: {
          root: {
            backgroundImage: 'none',
            border: `1px solid ${isDark ? '#263449' : '#cbd5e1'}`,
            boxShadow: isDark
              ? '0 4px 16px rgba(0, 0, 0, 0.25)'
              : '0 2px 10px rgba(15, 23, 42, 0.06)',
          },
        },
      },
      MuiCard: {
        styleOverrides: {
          root: {
            backgroundImage: 'none',
            border: `1px solid ${isDark ? '#263449' : '#cbd5e1'}`,
            backgroundColor: isDark ? '#131d31' : '#ffffff',
            boxShadow: isDark
              ? '0 4px 16px rgba(0, 0, 0, 0.25)'
              : '0 2px 10px rgba(15, 23, 42, 0.06)',
          },
        },
      },
      MuiAppBar: {
        styleOverrides: {
          root: {
            borderBottom: `1px solid ${isDark ? '#263449' : '#cbd5e1'}`,
            backgroundColor: isDark ? '#0f172a' : '#ffffff',
            color: isDark ? '#f8fafc' : '#0f172a',
            backgroundImage: 'none',
          },
        },
      },
      MuiTab: {
        styleOverrides: {
          root: {
            fontWeight: 600,
            fontSize: '0.875rem',
            minHeight: 44,
          },
        },
      },
    },
  });
};

export const theme = createAppTheme('dark');
