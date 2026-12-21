import React, { useMemo, useState } from 'react';
import { RefreshCw, Search } from 'lucide-react';
import { useGcs } from '../context/GcsContext';
import { ApiHttpError, apiGetEvents } from '../services/api';
import type { EventRecord } from '../types/gcs';
import { formatIsoDateTime } from '../utils/formatters';
import { StatusBadge } from '../components/instruments/StatusBadge';

const SEVERITIES = ['ALL', 'INFO', 'WARN', 'ERROR', 'CRITICAL'] as const;
const CATEGORIES = [
  'ALL',
  'SYSTEM',
  'SAFETY',
  'SIMULATION',
  'MISSION',
  'COMMAND',
  'WEBSOCKET',
] as const;

export const EventLogPage: React.FC = () => {
  const { events, setApiError } = useGcs();
  const [severityFilter, setSeverityFilter] = useState<string>('ALL');
  const [categoryFilter, setCategoryFilter] = useState<string>('ALL');
  const [searchText, setSearchText] = useState<string>('');
  const [queriedRows, setQueriedRows] = useState<EventRecord[] | null>(null);
  const [loading, setLoading] = useState(false);

  const handleQuerySql = async () => {
    setLoading(true);
    try {
      const rows = await apiGetEvents({
        limit: 300,
        severity: severityFilter,
        category: categoryFilter,
      });
      setQueriedRows(rows.slice(0, 300));
    } catch (err) {
      setApiError(
        err instanceof ApiHttpError
          ? `[${err.status} ${err.code}] ${err.detail}`
          : err instanceof Error
            ? err.message
            : 'Failed to query SQLite events'
      );
    } finally {
      setLoading(false);
    }
  };

  const activeSource = queriedRows ?? events;

  const filteredEvents = useMemo(() => {
    const q = searchText.trim().toLowerCase();
    return activeSource
      .filter((ev) => {
        if (severityFilter !== 'ALL' && ev.severity !== severityFilter) return false;
        if (categoryFilter !== 'ALL' && ev.category !== categoryFilter) return false;
        if (q.length > 0) {
          const hay = `${ev.message} ${ev.category} ${ev.severity} ${
            ev.details ? JSON.stringify(ev.details) : ''
          }`.toLowerCase();
          if (!hay.includes(q)) return false;
        }
        return true;
      })
      .slice(0, 300);
  }, [activeSource, categoryFilter, searchText, severityFilter]);

  return (
    <div className="space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h1 className="text-base font-mono-tech font-bold uppercase tracking-wider text-slate-100">
            System & Safety Event Log
          </h1>
          <p className="text-xs text-[#8b9bb0]">
            Persisted SQLite audit trail + live WebSocket alerts (capped at 300 visible rows)
          </p>
        </div>
        <div className="flex items-center gap-2">
          {queriedRows !== null && (
            <button
              type="button"
              onClick={() => setQueriedRows(null)}
              className="px-2.5 py-1.5 rounded bg-[#151e28] border border-[#2a3748] text-xs font-mono-tech text-slate-300 cursor-pointer"
            >
              USE LIVE STREAM ({events.length})
            </button>
          )}
          <button
            type="button"
            disabled={loading}
            onClick={() => void handleQuerySql()}
            className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-cyan-700 hover:bg-cyan-600 disabled:opacity-50 text-xs font-mono-tech font-semibold text-white cursor-pointer"
          >
            <RefreshCw className={`w-3.5 h-3.5 ${loading ? 'animate-spin' : ''}`} />
            <span>{loading ? 'QUERYING...' : 'QUERY SQLITE'}</span>
          </button>
        </div>
      </div>

      {/* Filter Bar */}
      <div className="gcs-panel p-3 flex flex-wrap items-center gap-3 text-xs font-mono-tech">
        <div className="flex items-center gap-1.5">
          <span className="text-[#8b9bb0] uppercase text-[10px]">Severity</span>
          <select
            value={severityFilter}
            onChange={(e) => setSeverityFilter(e.target.value)}
            className="bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
          >
            {SEVERITIES.map((s) => (
              <option key={s} value={s}>
                {s}
              </option>
            ))}
          </select>
        </div>

        <div className="flex items-center gap-1.5">
          <span className="text-[#8b9bb0] uppercase text-[10px]">Category</span>
          <select
            value={categoryFilter}
            onChange={(e) => setCategoryFilter(e.target.value)}
            className="bg-[#090d11] border border-[#2a3748] rounded px-2 py-1 text-slate-100"
          >
            {CATEGORIES.map((c) => (
              <option key={c} value={c}>
                {c}
              </option>
            ))}
          </select>
        </div>

        <div className="flex-1 min-w-[200px] relative">
          <Search className="w-3.5 h-3.5 text-[#8b9bb0] absolute left-2.5 top-1/2 -translate-y-1/2" />
          <input
            type="text"
            value={searchText}
            onChange={(e) => setSearchText(e.target.value)}
            placeholder="Search message, category, details..."
            className="w-full bg-[#090d11] border border-[#2a3748] rounded pl-8 pr-2.5 py-1 text-slate-100 placeholder:text-slate-600"
          />
        </div>

        <span className="text-[11px] text-[#8b9bb0]">
          Showing {filteredEvents.length} / {activeSource.length}
        </span>
      </div>

      {/* Event Table */}
      <div className="gcs-panel overflow-hidden">
        <div className="overflow-x-auto max-h-[600px] overflow-y-auto">
          <table className="w-full text-left border-collapse font-mono-tech text-xs">
            <thead className="sticky top-0 bg-[#141c25] border-b border-[#212c3a] text-[11px] uppercase text-[#8b9bb0]">
              <tr>
                <th className="py-2 px-3">Timestamp (UTC)</th>
                <th className="py-2 px-3">Severity</th>
                <th className="py-2 px-3">Category</th>
                <th className="py-2 px-3">Message</th>
                <th className="py-2 px-3">Details</th>
              </tr>
            </thead>
            <tbody className="divide-y divide-[#1a2430]">
              {filteredEvents.length === 0 ? (
                <tr>
                  <td colSpan={5} className="py-6 text-center text-slate-500">
                    NO EVENTS MATCH CURRENT FILTERS
                  </td>
                </tr>
              ) : (
                filteredEvents.map((ev, idx) => (
                  <tr key={`${ev.id ?? 'ws'}-${ev.timestamp_ms}-${idx}`} className="hover:bg-[#121a23]">
                    <td className="py-2 px-3 whitespace-nowrap text-[#9fb0c4]">
                      {formatIsoDateTime(ev.timestamp_ms)}
                    </td>
                    <td className="py-2 px-3 whitespace-nowrap">
                      <StatusBadge status={ev.severity} />
                    </td>
                    <td className="py-2 px-3 whitespace-nowrap text-cyan-300">{ev.category}</td>
                    <td className="py-2 px-3 text-slate-100">{ev.message}</td>
                    <td className="py-2 px-3 text-[11px] text-[#8b9bb0] max-w-xs truncate">
                      {ev.details ? JSON.stringify(ev.details) : 'N/A'}
                    </td>
                  </tr>
                ))
              )}
            </tbody>
          </table>
        </div>
      </div>
    </div>
  );
};
