import React, { useMemo } from 'react';
import {
  CategoryScale,
  Chart as ChartJS,
  Filler,
  Legend,
  LinearScale,
  LineElement,
  PointElement,
  Tooltip,
  type ChartData,
  type ChartOptions,
} from 'chart.js';
import { Line } from 'react-chartjs-2';

ChartJS.register(
  CategoryScale,
  LinearScale,
  PointElement,
  LineElement,
  Tooltip,
  Legend,
  Filler
);

export interface TelemetryChartSeries {
  label: string;
  data: Array<number | null>;
  color: string;
  yAxisID?: 'y' | 'y1';
}

export interface TelemetryChartProps {
  title: string;
  unit?: string;
  secondaryUnit?: string;
  labels: string[];
  series: TelemetryChartSeries[];
  height?: number;
  stale?: boolean;
}

export const TelemetryChart: React.FC<TelemetryChartProps> = ({
  title,
  unit = '',
  secondaryUnit,
  labels,
  series,
  height = 200,
  stale = false,
}) => {
  const hasSecondaryAxis = useMemo(
    () => series.some((s) => s.yAxisID === 'y1'),
    [series]
  );

  const chartData = useMemo<ChartData<'line'>>(
    () => ({
      labels,
      datasets: series.map((s) => ({
        label: s.label,
        data: s.data,
        borderColor: s.color,
        backgroundColor: s.color,
        borderWidth: 1.75,
        pointRadius: 0,
        pointHoverRadius: 3,
        tension: 0.15,
        spanGaps: false,
        yAxisID: s.yAxisID ?? 'y',
      })),
    }),
    [labels, series]
  );

  const options = useMemo<ChartOptions<'line'>>(
    () => ({
      responsive: true,
      maintainAspectRatio: false,
      animation: false,
      interaction: {
        mode: 'index',
        intersect: false,
      },
      plugins: {
        legend: {
          display: true,
          position: 'top',
          align: 'end',
          labels: {
            color: '#cbd5e1',
            boxWidth: 12,
            boxHeight: 2,
            font: {
              family: '"JetBrains Mono", ui-monospace, monospace',
              size: 10,
            },
          },
        },
        tooltip: {
          backgroundColor: '#090d11',
          borderColor: '#2a3748',
          borderWidth: 1,
          titleColor: '#94a3b8',
          bodyColor: '#e2e8f0',
          titleFont: {
            family: '"JetBrains Mono", ui-monospace, monospace',
            size: 10,
          },
          bodyFont: {
            family: '"JetBrains Mono", ui-monospace, monospace',
            size: 11,
          },
        },
      },
      scales: {
        x: {
          grid: {
            color: '#18222e',
          },
          ticks: {
            color: '#64748b',
            maxTicksLimit: 6,
            font: {
              family: '"JetBrains Mono", ui-monospace, monospace',
              size: 10,
            },
          },
        },
        y: {
          position: 'left',
          title: unit
            ? {
                display: true,
                text: unit,
                color: '#8b9bb0',
                font: {
                  family: '"JetBrains Mono", ui-monospace, monospace',
                  size: 10,
                },
              }
            : undefined,
          grid: {
            color: '#18222e',
          },
          ticks: {
            color: '#8b9bb0',
            font: {
              family: '"JetBrains Mono", ui-monospace, monospace',
              size: 10,
            },
          },
        },
        ...(hasSecondaryAxis
          ? {
              y1: {
                position: 'right' as const,
                title: secondaryUnit
                  ? {
                      display: true,
                      text: secondaryUnit,
                      color: '#8b9bb0',
                      font: {
                        family: '"JetBrains Mono", ui-monospace, monospace',
                        size: 10,
                      },
                    }
                  : undefined,
                grid: {
                  drawOnChartArea: false,
                },
                ticks: {
                  color: '#8b9bb0',
                  font: {
                    family: '"JetBrains Mono", ui-monospace, monospace',
                    size: 10,
                  },
                },
              },
            }
          : {}),
      },
    }),
    [hasSecondaryAxis, secondaryUnit, unit]
  );

  return (
    <div className="gcs-panel p-3 flex flex-col gap-2">
      <div className="flex items-center justify-between gap-2">
        <span className="text-xs font-mono-tech uppercase tracking-wider text-slate-200 font-semibold">
          {title}
        </span>
        <div className="flex items-center gap-2 text-[11px] font-mono-tech text-[#8b9bb0]">
          {unit && <span>[{unit}{secondaryUnit ? ` / ${secondaryUnit}` : ''}]</span>}
          {stale && (
            <span className="px-1.5 py-0.5 rounded bg-[#221907] text-amber-300 border border-dashed border-amber-500/75 text-[10px]">
              STALE
            </span>
          )}
        </div>
      </div>
      <div style={{ height }} className="w-full relative">
        {labels.length === 0 ? (
          <div className="h-full flex items-center justify-center text-xs font-mono-tech text-slate-500 border border-dashed border-[#212c3a] rounded">
            NO TELEMETRY SAMPLES BUFFERED
          </div>
        ) : (
          <Line data={chartData} options={options} />
        )}
      </div>
    </div>
  );
};
