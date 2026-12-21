import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import maplibregl, {
  type GeoJSONSource,
  type MapMouseEvent,
  type StyleSpecification,
} from 'maplibre-gl';
import { Crosshair, Home, Layers, LocateFixed, Maximize2, Minus, Plus } from 'lucide-react';
import type { WaypointInput } from '../../types/gcs';
import {
  MISSION_LIMITS,
  formatBearingDeg,
  formatCoord,
  formatDistanceM,
  generateCircleRing,
  nedOffsetMeters,
  nedToLatLon,
} from '../../utils/geodesy';

export interface TacticalMapCanvasProps {
  homeLat: number;
  homeLon: number;
  vehicleLat?: number | null;
  vehicleLon?: number | null;
  vehicleHeadingDeg?: number | null;
  /** Flight breadcrumb trail in GeoJSON [lon_deg, lat_deg] order. */
  trail?: Array<[number, number]>;
  waypoints?: WaypointInput[];
  activeWaypointIndex?: number | null;
  geofenceRadiusM?: number;
  interactiveAddWaypoint?: boolean;
  onMapClickAddWaypoint?: (latDeg: number, lonDeg: number) => void;
  heightClassName?: string;
}

interface CursorReadout {
  lat: number;
  lon: number;
  northM: number;
  eastM: number;
  distM: number;
  bearingDeg: number;
}

const MAX_TRAIL_RENDER = 200;
const RANGE_RING_RADII_M = [50, 100, 250, 500];
const SVG_W = 800;
const SVG_H = 560;

const TACTICAL_OFFLINE_STYLE: StyleSpecification = {
  version: 8,
  name: 'VEGAPILOT Tactical Dark Offline',
  sources: {},
  layers: [
    {
      id: 'tactical-background',
      type: 'background',
      paint: {
        'background-color': '#090d11',
      },
    },
  ],
};

function detectWebGLSupport(): boolean {
  if (typeof window === 'undefined' || typeof document === 'undefined') {
    return false;
  }
  try {
    const canvas = document.createElement('canvas');
    const gl =
      canvas.getContext('webgl2', { failIfMajorPerformanceCaveat: false }) ||
      canvas.getContext('webgl', { failIfMajorPerformanceCaveat: false }) ||
      canvas.getContext('experimental-webgl');
    return Boolean(gl);
  } catch {
    return false;
  }
}

function createCanvasImage(
  size: number,
  draw: (ctx: CanvasRenderingContext2D, size: number) => void,
): ImageData | null {
  try {
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d');
    if (!ctx) return null;
    draw(ctx, size);
    return ctx.getImageData(0, 0, size, size);
  } catch {
    return null;
  }
}

function registerTacticalIcons(map: maplibregl.Map): void {
  if (!map.hasImage('vp-home-beacon')) {
    const homeImg = createCanvasImage(36, (ctx, s) => {
      const c = s / 2;
      ctx.clearRect(0, 0, s, s);
      ctx.fillStyle = '#091512';
      ctx.strokeStyle = '#10b981';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(c, 4);
      ctx.lineTo(s - 4, c);
      ctx.lineTo(c, s - 4);
      ctx.lineTo(4, c);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      // Letter H drawn purely via strokes (no font dependency)
      ctx.strokeStyle = '#a7f3d0';
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(c - 4.5, c - 5.5);
      ctx.lineTo(c - 4.5, c + 5.5);
      ctx.moveTo(c + 4.5, c - 5.5);
      ctx.lineTo(c + 4.5, c + 5.5);
      ctx.moveTo(c - 4.5, c);
      ctx.lineTo(c + 4.5, c);
      ctx.stroke();
    });
    if (homeImg) {
      map.addImage('vp-home-beacon', homeImg);
    }
  }

  if (!map.hasImage('vp-vehicle-arrow')) {
    const uavImg = createCanvasImage(44, (ctx, s) => {
      const c = s / 2;
      ctx.clearRect(0, 0, s, s);
      // Outer heading chevron pointing North (0 deg)
      ctx.fillStyle = '#0b1620';
      ctx.strokeStyle = '#22d3ee';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(c, 4);
      ctx.lineTo(s - 8, s - 9);
      ctx.lineTo(c, s - 15);
      ctx.lineTo(8, s - 9);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      // Bright nose tip & center dot
      ctx.fillStyle = '#22d3ee';
      ctx.beginPath();
      ctx.moveTo(c, 7);
      ctx.lineTo(c + 5, 19);
      ctx.lineTo(c, 16);
      ctx.lineTo(c - 5, 19);
      ctx.closePath();
      ctx.fill();

      ctx.fillStyle = '#e0f2fe';
      ctx.beginPath();
      ctx.arc(c, c + 2, 2.5, 0, Math.PI * 2);
      ctx.fill();
    });
    if (uavImg) {
      map.addImage('vp-vehicle-arrow', uavImg);
    }
  }

  const drawWpBadge = (label: string, active: boolean): ImageData | null =>
    createCanvasImage(34, (ctx, s) => {
      const c = s / 2;
      ctx.clearRect(0, 0, s, s);
      ctx.fillStyle = active ? '#291c07' : '#0b131b';
      ctx.strokeStyle = active ? '#f59e0b' : '#22d3ee';
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.arc(c, c, c - 3, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = active ? '#fde68a' : '#cffafe';
      ctx.font = 'bold 14px monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(label, c, c + 0.5);
    });

  for (let n = 1; n <= 5; n += 1) {
    const id = `vp-wp-${n}`;
    if (!map.hasImage(id)) {
      const img = drawWpBadge(String(n), false);
      if (img) map.addImage(id, img);
    }
    const activeId = `vp-wp-active-${n}`;
    if (!map.hasImage(activeId)) {
      const img = drawWpBadge(String(n), true);
      if (img) map.addImage(activeId, img);
    }
  }
  if (!map.hasImage('vp-wp-generic')) {
    const img = drawWpBadge('W', false);
    if (img) map.addImage('vp-wp-generic', img);
  }
  if (!map.hasImage('vp-wp-active-generic')) {
    const img = drawWpBadge('W', true);
    if (img) map.addImage('vp-wp-active-generic', img);
  }
}

function buildGridGeoJson(homeLat: number, homeLon: number, extentM: number) {
  const features: GeoJSON.Feature<GeoJSON.LineString>[] = [];
  const span = Math.max(250, Math.ceil(extentM / 250) * 250);
  const step = 250;

  for (let offset = -span; offset <= span; offset += step) {
    const isAxis = offset === 0;
    // North-South line at east = offset
    const sPt = nedToLatLon(homeLat, homeLon, -span, offset);
    const nPt = nedToLatLon(homeLat, homeLon, span, offset);
    features.push({
      type: 'Feature',
      properties: { kind: isAxis ? 'axis' : 'grid' },
      geometry: {
        type: 'LineString',
        coordinates: [
          [sPt.lon, sPt.lat],
          [nPt.lon, nPt.lat],
        ],
      },
    });

    // East-West line at north = offset
    const wPt = nedToLatLon(homeLat, homeLon, offset, -span);
    const ePt = nedToLatLon(homeLat, homeLon, offset, span);
    features.push({
      type: 'Feature',
      properties: { kind: isAxis ? 'axis' : 'grid' },
      geometry: {
        type: 'LineString',
        coordinates: [
          [wPt.lon, wPt.lat],
          [ePt.lon, ePt.lat],
        ],
      },
    });
  }

  return {
    type: 'FeatureCollection' as const,
    features,
  };
}

function buildRangeRingsGeoJson(
  homeLat: number,
  homeLon: number,
  geofenceRadiusM: number,
) {
  const features: GeoJSON.Feature<GeoJSON.LineString>[] = [];
  for (const r of RANGE_RING_RADII_M) {
    if (r >= geofenceRadiusM) continue;
    const ring = generateCircleRing(homeLat, homeLon, r, 64);
    if (ring.length > 0) {
      features.push({
        type: 'Feature',
        properties: { radiusM: r },
        geometry: { type: 'LineString', coordinates: ring },
      });
    }
  }
  return {
    type: 'FeatureCollection' as const,
    features,
  };
}

function buildGeofenceGeoJson(
  homeLat: number,
  homeLon: number,
  geofenceRadiusM: number,
) {
  const ring = generateCircleRing(homeLat, homeLon, geofenceRadiusM, 72);
  return {
    type: 'FeatureCollection' as const,
    features:
      ring.length > 0
        ? [
            {
              type: 'Feature' as const,
              properties: { radiusM: geofenceRadiusM },
              geometry: {
                type: 'Polygon' as const,
                coordinates: [ring],
              },
            },
          ]
        : [],
  };
}

function buildWaypointRingsGeoJson(
  waypoints: WaypointInput[],
  activeWaypointIndex: number | null | undefined,
) {
  const features: GeoJSON.Feature<GeoJSON.Polygon>[] = [];
  for (let i = 0; i < waypoints.length; i += 1) {
    const wp = waypoints[i];
    if (
      !Number.isFinite(wp.lat_deg) ||
      !Number.isFinite(wp.lon_deg) ||
      !Number.isFinite(wp.acceptance_radius_m) ||
      wp.acceptance_radius_m <= 0
    ) {
      continue;
    }
    const ring = generateCircleRing(wp.lat_deg, wp.lon_deg, wp.acceptance_radius_m, 32);
    if (ring.length > 0) {
      features.push({
        type: 'Feature',
        properties: {
          seq: i,
          active: activeWaypointIndex === i ? 1 : 0,
        },
        geometry: { type: 'Polygon', coordinates: [ring] },
      });
    }
  }
  return {
    type: 'FeatureCollection' as const,
    features,
  };
}

function buildRouteGeoJson(
  homeLat: number,
  homeLon: number,
  waypoints: WaypointInput[],
) {
  const features: GeoJSON.Feature<GeoJSON.LineString>[] = [];
  const validWps = waypoints.filter(
    (wp) => Number.isFinite(wp.lat_deg) && Number.isFinite(wp.lon_deg),
  );
  if (validWps.length > 0) {
    features.push({
      type: 'Feature',
      properties: { leg: 'lead' },
      geometry: {
        type: 'LineString',
        coordinates: [
          [homeLon, homeLat],
          [validWps[0].lon_deg, validWps[0].lat_deg],
        ],
      },
    });
  }
  if (validWps.length >= 2) {
    features.push({
      type: 'Feature',
      properties: { leg: 'route' },
      geometry: {
        type: 'LineString',
        coordinates: validWps.map((wp) => [wp.lon_deg, wp.lat_deg]),
      },
    });
  }
  return {
    type: 'FeatureCollection' as const,
    features,
  };
}

function buildWaypointsGeoJson(
  waypoints: WaypointInput[],
  activeWaypointIndex: number | null | undefined,
) {
  const features: GeoJSON.Feature<GeoJSON.Point>[] = waypoints
    .filter((wp) => Number.isFinite(wp.lat_deg) && Number.isFinite(wp.lon_deg))
    .map((wp, idx) => {
      const n = idx + 1;
      const isActive = activeWaypointIndex === idx;
      const suffix = n >= 1 && n <= 5 ? String(n) : 'generic';
      const iconImage = isActive ? `vp-wp-active-${suffix}` : `vp-wp-${suffix}`;
      return {
        type: 'Feature',
        properties: {
          seq: idx,
          number: n,
          active: isActive ? 1 : 0,
          iconImage,
        },
        geometry: {
          type: 'Point',
          coordinates: [wp.lon_deg, wp.lat_deg],
        },
      };
    });

  return {
    type: 'FeatureCollection' as const,
    features,
  };
}

function buildTrailGeoJson(trail: Array<[number, number]>) {
  const valid = trail
    .filter(
      (pt) =>
        Array.isArray(pt) &&
        pt.length >= 2 &&
        Number.isFinite(pt[0]) &&
        Number.isFinite(pt[1]),
    )
    .slice(-MAX_TRAIL_RENDER);

  return {
    type: 'FeatureCollection' as const,
    features:
      valid.length >= 2
        ? [
            {
              type: 'Feature' as const,
              properties: {},
              geometry: {
                type: 'LineString' as const,
                coordinates: valid,
              },
            },
          ]
        : [],
  };
}

function buildHomeGeoJson(homeLat: number, homeLon: number) {
  return {
    type: 'FeatureCollection' as const,
    features:
      Number.isFinite(homeLat) && Number.isFinite(homeLon)
        ? [
            {
              type: 'Feature' as const,
              properties: {},
              geometry: {
                type: 'Point' as const,
                coordinates: [homeLon, homeLat],
              },
            },
          ]
        : [],
  };
}

function buildVehicleGeoJson(
  vehicleLat: number | null | undefined,
  vehicleLon: number | null | undefined,
  headingDeg: number | null | undefined,
) {
  const hasVehicle =
    typeof vehicleLat === 'number' &&
    Number.isFinite(vehicleLat) &&
    typeof vehicleLon === 'number' &&
    Number.isFinite(vehicleLon);
  const heading =
    typeof headingDeg === 'number' && Number.isFinite(headingDeg)
      ? ((headingDeg % 360) + 360) % 360
      : 0;

  return {
    type: 'FeatureCollection' as const,
    features: hasVehicle
      ? [
          {
            type: 'Feature' as const,
            properties: { heading },
            geometry: {
              type: 'Point' as const,
              coordinates: [vehicleLon as number, vehicleLat as number],
            },
          },
        ]
      : [],
  };
}

export const TacticalMapCanvas: React.FC<TacticalMapCanvasProps> = ({
  homeLat,
  homeLon,
  vehicleLat = null,
  vehicleLon = null,
  vehicleHeadingDeg = null,
  trail = [],
  waypoints = [],
  activeWaypointIndex = null,
  geofenceRadiusM = MISSION_LIMITS.MAX_GEOFENCE_M,
  interactiveAddWaypoint = false,
  onMapClickAddWaypoint,
  heightClassName = 'h-[480px]',
}) => {
  const safeHomeLat = Number.isFinite(homeLat) ? homeLat : 13.0;
  const safeHomeLon = Number.isFinite(homeLon) ? homeLon : 77.5;
  const safeGeofenceM =
    Number.isFinite(geofenceRadiusM) && geofenceRadiusM > 0
      ? geofenceRadiusM
      : MISSION_LIMITS.MAX_GEOFENCE_M;

  const hasVehicle =
    typeof vehicleLat === 'number' &&
    Number.isFinite(vehicleLat) &&
    typeof vehicleLon === 'number' &&
    Number.isFinite(vehicleLon);

  const webglCapable = useMemo(() => detectWebGLSupport(), []);
  const [useSvgFallback, setUseSvgFallback] = useState<boolean>(() => !webglCapable);
  const [mapReady, setMapReady] = useState<boolean>(false);
  const [cursor, setCursor] = useState<CursorReadout | null>(null);

  // MapLibre refs
  const mapContainerRef = useRef<HTMLDivElement | null>(null);
  const mapInstanceRef = useRef<maplibregl.Map | null>(null);
  const interactiveAddRef = useRef(interactiveAddWaypoint);
  const onAddCallbackRef = useRef(onMapClickAddWaypoint);
  const homeRef = useRef({ lat: safeHomeLat, lon: safeHomeLon });
  const prevHomeRef = useRef({ lat: safeHomeLat, lon: safeHomeLon });

  interactiveAddRef.current = interactiveAddWaypoint;
  onAddCallbackRef.current = onMapClickAddWaypoint;
  homeRef.current = { lat: safeHomeLat, lon: safeHomeLon };

  // SVG interactive state (fallback or operator toggle)
  const svgRef = useRef<SVGSVGElement | null>(null);
  const [svgPanM, setSvgPanM] = useState<{ northM: number; eastM: number }>({
    northM: 0,
    eastM: 0,
  });
  const [svgPxPerM, setSvgPxPerM] = useState<number>(() =>
    Math.min(SVG_W, SVG_H) / (2.3 * safeGeofenceM),
  );
  const dragStateRef = useRef<{
    dragging: boolean;
    startX: number;
    startY: number;
    startPanN: number;
    startPanE: number;
    moved: boolean;
  } | null>(null);

  // GeoJSON data bundles
  const geoData = useMemo(
    () => ({
      grid: buildGridGeoJson(safeHomeLat, safeHomeLon, safeGeofenceM * 1.15),
      rangeRings: buildRangeRingsGeoJson(safeHomeLat, safeHomeLon, safeGeofenceM),
      geofence: buildGeofenceGeoJson(safeHomeLat, safeHomeLon, safeGeofenceM),
      wpRings: buildWaypointRingsGeoJson(waypoints, activeWaypointIndex),
      route: buildRouteGeoJson(safeHomeLat, safeHomeLon, waypoints),
      trail: buildTrailGeoJson(trail),
      home: buildHomeGeoJson(safeHomeLat, safeHomeLon),
      waypoints: buildWaypointsGeoJson(waypoints, activeWaypointIndex),
      vehicle: buildVehicleGeoJson(vehicleLat, vehicleLon, vehicleHeadingDeg),
    }),
    [
      safeHomeLat,
      safeHomeLon,
      safeGeofenceM,
      waypoints,
      activeWaypointIndex,
      trail,
      vehicleLat,
      vehicleLon,
      vehicleHeadingDeg,
    ],
  );

  const geoDataRef = useRef(geoData);
  geoDataRef.current = geoData;

  const syncAllSources = useCallback((map: maplibregl.Map) => {
    const d = geoDataRef.current;
    const updates: Array<[string, GeoJSON.GeoJSON]> = [
      ['tactical-grid', d.grid],
      ['range-rings', d.rangeRings],
      ['geofence-ring', d.geofence],
      ['wp-acceptance-rings', d.wpRings],
      ['planned-route', d.route],
      ['flight-trail', d.trail],
      ['home-beacon', d.home],
      ['waypoints', d.waypoints],
      ['vehicle', d.vehicle],
    ];
    for (const [sourceId, payload] of updates) {
      const src = map.getSource(sourceId) as GeoJSONSource | undefined;
      if (src) {
        src.setData(payload);
      }
    }
  }, []);

  // Initialize MapLibre when in WebGL mode
  useEffect(() => {
    if (useSvgFallback) {
      return;
    }
    const container = mapContainerRef.current;
    if (!container) {
      return;
    }

    let map: maplibregl.Map | null = null;
    try {
      map = new maplibregl.Map({
        container,
        style: TACTICAL_OFFLINE_STYLE,
        center: [homeRef.current.lon, homeRef.current.lat],
        zoom: 14.3,
        minZoom: 10,
        maxZoom: 20,
        attributionControl: false,
        dragRotate: false,
        pitchWithRotate: false,
      });
    } catch {
      setUseSvgFallback(true);
      return;
    }

    mapInstanceRef.current = map;
    setMapReady(false);

    map.on('error', (evt) => {
      const errMsg =
        evt?.error instanceof Error ? evt.error.message.toLowerCase() : '';
      if (errMsg.includes('webgl') || errMsg.includes('context')) {
        setUseSvgFallback(true);
      }
    });

    map.on('load', () => {
      if (!map) return;
      try {
        registerTacticalIcons(map);
        const d = geoDataRef.current;

        map.addSource('tactical-grid', { type: 'geojson', data: d.grid });
        map.addSource('range-rings', { type: 'geojson', data: d.rangeRings });
        map.addSource('geofence-ring', { type: 'geojson', data: d.geofence });
        map.addSource('wp-acceptance-rings', { type: 'geojson', data: d.wpRings });
        map.addSource('planned-route', { type: 'geojson', data: d.route });
        map.addSource('flight-trail', { type: 'geojson', data: d.trail });
        map.addSource('home-beacon', { type: 'geojson', data: d.home });
        map.addSource('waypoints', { type: 'geojson', data: d.waypoints });
        map.addSource('vehicle', { type: 'geojson', data: d.vehicle });

        map.addLayer({
          id: 'tactical-grid-minor',
          type: 'line',
          source: 'tactical-grid',
          filter: ['==', ['get', 'kind'], 'grid'],
          paint: {
            'line-color': '#18222e',
            'line-width': 1,
          },
        });

        map.addLayer({
          id: 'tactical-grid-axis',
          type: 'line',
          source: 'tactical-grid',
          filter: ['==', ['get', 'kind'], 'axis'],
          paint: {
            'line-color': '#263547',
            'line-width': 1.25,
            'line-dasharray': [4, 4],
          },
        });

        map.addLayer({
          id: 'range-rings-line',
          type: 'line',
          source: 'range-rings',
          paint: {
            'line-color': '#2b3b4e',
            'line-width': 1,
            'line-dasharray': [3, 3],
          },
        });

        map.addLayer({
          id: 'geofence-fill',
          type: 'fill',
          source: 'geofence-ring',
          paint: {
            'fill-color': '#f59e0b',
            'fill-opacity': 0.03,
          },
        });

        map.addLayer({
          id: 'geofence-line',
          type: 'line',
          source: 'geofence-ring',
          paint: {
            'line-color': '#f59e0b',
            'line-width': 1.8,
            'line-dasharray': [5, 3],
          },
        });

        map.addLayer({
          id: 'wp-acceptance-fill',
          type: 'fill',
          source: 'wp-acceptance-rings',
          paint: {
            'fill-color': [
              'case',
              ['==', ['get', 'active'], 1],
              '#f59e0b',
              '#22d3ee',
            ],
            'fill-opacity': 0.1,
          },
        });

        map.addLayer({
          id: 'wp-acceptance-line',
          type: 'line',
          source: 'wp-acceptance-rings',
          paint: {
            'line-color': [
              'case',
              ['==', ['get', 'active'], 1],
              '#f59e0b',
              '#22d3ee',
            ],
            'line-width': 1.2,
          },
        });

        map.addLayer({
          id: 'planned-route-lead',
          type: 'line',
          source: 'planned-route',
          filter: ['==', ['get', 'leg'], 'lead'],
          paint: {
            'line-color': '#38bdf8',
            'line-width': 1.6,
            'line-dasharray': [3, 3],
            'line-opacity': 0.75,
          },
        });

        map.addLayer({
          id: 'planned-route-main',
          type: 'line',
          source: 'planned-route',
          filter: ['==', ['get', 'leg'], 'route'],
          paint: {
            'line-color': '#22d3ee',
            'line-width': 2.2,
          },
        });

        map.addLayer({
          id: 'flight-trail-line',
          type: 'line',
          source: 'flight-trail',
          paint: {
            'line-color': '#10b981',
            'line-width': 2.2,
            'line-opacity': 0.9,
          },
        });

        map.addLayer({
          id: 'home-beacon-symbol',
          type: 'symbol',
          source: 'home-beacon',
          layout: {
            'icon-image': 'vp-home-beacon',
            'icon-size': 0.85,
            'icon-allow-overlap': true,
            'icon-ignore-placement': true,
          },
        });

        map.addLayer({
          id: 'waypoints-symbol',
          type: 'symbol',
          source: 'waypoints',
          layout: {
            'icon-image': ['get', 'iconImage'],
            'icon-size': 0.9,
            'icon-allow-overlap': true,
            'icon-ignore-placement': true,
          },
        });

        map.addLayer({
          id: 'vehicle-symbol',
          type: 'symbol',
          source: 'vehicle',
          layout: {
            'icon-image': 'vp-vehicle-arrow',
            'icon-size': 0.95,
            'icon-rotate': ['get', 'heading'],
            'icon-rotation-alignment': 'map',
            'icon-allow-overlap': true,
            'icon-ignore-placement': true,
          },
        });

        setMapReady(true);
      } catch {
        setUseSvgFallback(true);
      }
    });

    const handleClick = (e: MapMouseEvent) => {
      if (!interactiveAddRef.current || !onAddCallbackRef.current) {
        return;
      }
      onAddCallbackRef.current(e.lngLat.lat, e.lngLat.lng);
    };

    const handleMouseMove = (e: MapMouseEvent) => {
      const { lat, lon } = homeRef.current;
      const offset = nedOffsetMeters(lat, lon, e.lngLat.lat, e.lngLat.lng);
      setCursor({
        lat: e.lngLat.lat,
        lon: e.lngLat.lng,
        northM: offset.northM,
        eastM: offset.eastM,
        distM: offset.distanceM,
        bearingDeg: offset.bearingDeg,
      });
    };

    map.on('click', handleClick);
    map.on('mousemove', handleMouseMove);

    return () => {
      map?.off('click', handleClick);
      map?.off('mousemove', handleMouseMove);
      map?.remove();
      mapInstanceRef.current = null;
      setMapReady(false);
    };
  }, [useSvgFallback]);

  // Sync GeoJSON data updates into MapLibre without recreating the map
  useEffect(() => {
    const map = mapInstanceRef.current;
    if (!map || !mapReady) return;
    syncAllSources(map);
  }, [geoData, mapReady, syncAllSources]);

  // Update MapLibre cursor when interactiveAddWaypoint toggles
  useEffect(() => {
    const map = mapInstanceRef.current;
    if (!map || useSvgFallback) return;
    try {
      map.getCanvas().style.cursor = interactiveAddWaypoint ? 'crosshair' : 'grab';
    } catch {
      // Ignore if canvas not initialized
    }
  }, [interactiveAddWaypoint, mapReady, useSvgFallback]);

  // Re-center map when home origin shifts significantly (e.g. mission loaded or live home set)
  useEffect(() => {
    const prev = prevHomeRef.current;
    const shifted =
      Math.abs(safeHomeLat - prev.lat) > 1e-5 ||
      Math.abs(safeHomeLon - prev.lon) > 1e-5;
    if (!shifted) return;
    prevHomeRef.current = { lat: safeHomeLat, lon: safeHomeLon };

    if (useSvgFallback) {
      setSvgPanM({ northM: 0, eastM: 0 });
      return;
    }
    const map = mapInstanceRef.current;
    if (map && mapReady) {
      map.easeTo({ center: [safeHomeLon, safeHomeLat], duration: 250 });
    }
  }, [safeHomeLat, safeHomeLon, useSvgFallback, mapReady]);

  // Non-passive wheel zoom on SVG tactical fallback (avoids passive-listener console warnings)
  useEffect(() => {
    if (!useSvgFallback) return;
    const svg = svgRef.current;
    if (!svg) return;
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const factor = e.deltaY < 0 ? 1.15 : 1 / 1.15;
      setSvgPxPerM((p) => Math.max(0.08, Math.min(8, p * factor)));
    };
    svg.addEventListener('wheel', onWheel, { passive: false });
    return () => {
      svg.removeEventListener('wheel', onWheel);
    };
  }, [useSvgFallback]);

  // Toolbar navigation actions
  const handleZoomIn = useCallback(() => {
    if (useSvgFallback) {
      setSvgPxPerM((p) => Math.min(8, p * 1.35));
      return;
    }
    mapInstanceRef.current?.zoomIn({ duration: 180 });
  }, [useSvgFallback]);

  const handleZoomOut = useCallback(() => {
    if (useSvgFallback) {
      setSvgPxPerM((p) => Math.max(0.08, p / 1.35));
      return;
    }
    mapInstanceRef.current?.zoomOut({ duration: 180 });
  }, [useSvgFallback]);

  const handleCenterHome = useCallback(() => {
    if (useSvgFallback) {
      setSvgPanM({ northM: 0, eastM: 0 });
      return;
    }
    mapInstanceRef.current?.easeTo({
      center: [safeHomeLon, safeHomeLat],
      zoom: 15,
      duration: 280,
    });
  }, [safeHomeLat, safeHomeLon, useSvgFallback]);

  const handleCenterVehicle = useCallback(() => {
    if (!hasVehicle) return;
    if (useSvgFallback) {
      const off = nedOffsetMeters(
        safeHomeLat,
        safeHomeLon,
        vehicleLat as number,
        vehicleLon as number,
      );
      setSvgPanM({ northM: off.northM, eastM: off.eastM });
      return;
    }
    mapInstanceRef.current?.easeTo({
      center: [vehicleLon as number, vehicleLat as number],
      zoom: 16,
      duration: 280,
    });
  }, [hasVehicle, safeHomeLat, safeHomeLon, useSvgFallback, vehicleLat, vehicleLon]);

  const handleFitArena = useCallback(() => {
    if (useSvgFallback) {
      setSvgPanM({ northM: 0, eastM: 0 });
      setSvgPxPerM(Math.min(SVG_W, SVG_H) / (2.25 * safeGeofenceM));
      return;
    }
    const map = mapInstanceRef.current;
    if (!map) return;
    const sw = nedToLatLon(safeHomeLat, safeHomeLon, -safeGeofenceM, -safeGeofenceM);
    const ne = nedToLatLon(safeHomeLat, safeHomeLon, safeGeofenceM, safeGeofenceM);
    map.fitBounds(
      [
        [sw.lon, sw.lat],
        [ne.lon, ne.lat],
      ],
      { padding: 24, duration: 280 },
    );
  }, [safeGeofenceM, safeHomeLat, safeHomeLon, useSvgFallback]);

  // SVG projection helpers
  const nedToSvg = useCallback(
    (northM: number, eastM: number) => ({
      x: SVG_W / 2 + (eastM - svgPanM.eastM) * svgPxPerM,
      y: SVG_H / 2 - (northM - svgPanM.northM) * svgPxPerM,
    }),
    [svgPanM, svgPxPerM],
  );

  const clientToSvgNed = useCallback(
    (clientX: number, clientY: number) => {
      const svg = svgRef.current;
      if (!svg) return null;
      const rect = svg.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return null;
      const scale = Math.min(rect.width / SVG_W, rect.height / SVG_H);
      const offsetX = (rect.width - SVG_W * scale) / 2;
      const offsetY = (rect.height - SVG_H * scale) / 2;
      const vbX = (clientX - rect.left - offsetX) / scale;
      const vbY = (clientY - rect.top - offsetY) / scale;
      const eastM = svgPanM.eastM + (vbX - SVG_W / 2) / svgPxPerM;
      const northM = svgPanM.northM - (vbY - SVG_H / 2) / svgPxPerM;
      return { northM, eastM };
    },
    [svgPanM, svgPxPerM],
  );

  const svgPoints = useMemo(() => {
    const wpProjected = waypoints.map((wp, idx) => {
      const off = nedOffsetMeters(safeHomeLat, safeHomeLon, wp.lat_deg, wp.lon_deg);
      const pos = nedToSvg(off.northM, off.eastM);
      return {
        idx,
        wp,
        northM: off.northM,
        eastM: off.eastM,
        x: pos.x,
        y: pos.y,
        rPx: Math.max(4, wp.acceptance_radius_m * svgPxPerM),
      };
    });

    const trailProjected = trail
      .slice(-MAX_TRAIL_RENDER)
      .map(([lon, lat]) => {
        const off = nedOffsetMeters(safeHomeLat, safeHomeLon, lat, lon);
        return nedToSvg(off.northM, off.eastM);
      })
      .filter((pt) => Number.isFinite(pt.x) && Number.isFinite(pt.y));

    const homePos = nedToSvg(0, 0);

    let vehiclePos: { x: number; y: number; heading: number } | null = null;
    if (hasVehicle) {
      const off = nedOffsetMeters(
        safeHomeLat,
        safeHomeLon,
        vehicleLat as number,
        vehicleLon as number,
      );
      const p = nedToSvg(off.northM, off.eastM);
      const heading =
        typeof vehicleHeadingDeg === 'number' && Number.isFinite(vehicleHeadingDeg)
          ? ((vehicleHeadingDeg % 360) + 360) % 360
          : 0;
      vehiclePos = { x: p.x, y: p.y, heading };
    }

    return { wpProjected, trailProjected, homePos, vehiclePos };
  }, [
    waypoints,
    trail,
    safeHomeLat,
    safeHomeLon,
    nedToSvg,
    svgPxPerM,
    hasVehicle,
    vehicleLat,
    vehicleLon,
    vehicleHeadingDeg,
  ]);

  const handleSvgPointerDown = (e: React.PointerEvent<SVGSVGElement>) => {
    dragStateRef.current = {
      dragging: true,
      startX: e.clientX,
      startY: e.clientY,
      startPanN: svgPanM.northM,
      startPanE: svgPanM.eastM,
      moved: false,
    };
  };

  const handleSvgPointerMove = (e: React.PointerEvent<SVGSVGElement>) => {
    const ned = clientToSvgNed(e.clientX, e.clientY);
    if (ned) {
      const ll = nedToLatLon(safeHomeLat, safeHomeLon, ned.northM, ned.eastM);
      const offset = nedOffsetMeters(safeHomeLat, safeHomeLon, ll.lat, ll.lon);
      setCursor({
        lat: ll.lat,
        lon: ll.lon,
        northM: offset.northM,
        eastM: offset.eastM,
        distM: offset.distanceM,
        bearingDeg: offset.bearingDeg,
      });
    }

    const drag = dragStateRef.current;
    const svg = svgRef.current;
    if (!drag || !drag.dragging || !svg) return;
    const dx = e.clientX - drag.startX;
    const dy = e.clientY - drag.startY;
    if (Math.hypot(dx, dy) > 4) {
      drag.moved = true;
    }
    if (drag.moved) {
      const rect = svg.getBoundingClientRect();
      const scale = Math.min(rect.width / SVG_W, rect.height / SVG_H) || 1;
      const dEast = -dx / (scale * svgPxPerM);
      const dNorth = dy / (scale * svgPxPerM);
      setSvgPanM({
        northM: drag.startPanN + dNorth,
        eastM: drag.startPanE + dEast,
      });
    }
  };

  const handleSvgPointerUp = (e: React.PointerEvent<SVGSVGElement>) => {
    const drag = dragStateRef.current;
    dragStateRef.current = null;
    if (drag && !drag.moved && interactiveAddWaypoint && onMapClickAddWaypoint) {
      const ned = clientToSvgNed(e.clientX, e.clientY);
      if (ned) {
        const ll = nedToLatLon(safeHomeLat, safeHomeLon, ned.northM, ned.eastM);
        if (Number.isFinite(ll.lat) && Number.isFinite(ll.lon)) {
          onMapClickAddWaypoint(ll.lat, ll.lon);
        }
      }
    }
  };

  return (
    <div
      className={`relative w-full overflow-hidden rounded-md border border-[#212c3a] bg-[#090d11] select-none ${heightClassName}`}
    >
      {/* MapLibre WebGL Container */}
      {!useSvgFallback && (
        <div
          ref={mapContainerRef}
          className="h-full w-full"
          aria-label="Tactical MapLibre Flight Map"
        />
      )}

      {/* Interactive SVG Tactical Fallback (Headless / No-WebGL / Operator Toggle) */}
      {useSvgFallback && (
        <svg
          ref={svgRef}
          viewBox={`0 0 ${SVG_W} ${SVG_H}`}
          preserveAspectRatio="xMidYMid meet"
          className={`h-full w-full bg-[#090d11] ${
            interactiveAddWaypoint ? 'cursor-crosshair' : 'cursor-grab active:cursor-grabbing'
          }`}
          onPointerDown={handleSvgPointerDown}
          onPointerMove={handleSvgPointerMove}
          onPointerUp={handleSvgPointerUp}
          onPointerLeave={() => {
            dragStateRef.current = null;
          }}
          aria-label="Interactive SVG Tactical Map"
        >
          {/* Metric 250m grid lines */}
          {[-1000, -750, -500, -250, 0, 250, 500, 750, 1000].map((m) => {
            const vStart = nedToSvg(-1250, m);
            const vEnd = nedToSvg(1250, m);
            const hStart = nedToSvg(m, -1250);
            const hEnd = nedToSvg(m, 1250);
            const isAxis = m === 0;
            return (
              <g key={`grid-${m}`}>
                <line
                  x1={vStart.x}
                  y1={vStart.y}
                  x2={vEnd.x}
                  y2={vEnd.y}
                  stroke={isAxis ? '#263547' : '#161f2b'}
                  strokeWidth={isAxis ? 1.2 : 1}
                  strokeDasharray={isAxis ? '4 4' : undefined}
                />
                <line
                  x1={hStart.x}
                  y1={hStart.y}
                  x2={hEnd.x}
                  y2={hEnd.y}
                  stroke={isAxis ? '#263547' : '#161f2b'}
                  strokeWidth={isAxis ? 1.2 : 1}
                  strokeDasharray={isAxis ? '4 4' : undefined}
                />
              </g>
            );
          })}

          {/* Range rings */}
          {RANGE_RING_RADII_M.filter((r) => r < safeGeofenceM).map((r) => (
            <g key={`ring-${r}`}>
              <circle
                cx={svgPoints.homePos.x}
                cy={svgPoints.homePos.y}
                r={r * svgPxPerM}
                fill="none"
                stroke="#2b3b4e"
                strokeWidth={1}
                strokeDasharray="3 3"
              />
              {r * svgPxPerM > 28 && (
                <text
                  x={svgPoints.homePos.x + 4}
                  y={svgPoints.homePos.y - r * svgPxPerM + 11}
                  fill="#64748b"
                  fontSize="10"
                  fontFamily="monospace"
                >
                  {r}m
                </text>
              )}
            </g>
          ))}

          {/* Geofence boundary circle */}
          <circle
            cx={svgPoints.homePos.x}
            cy={svgPoints.homePos.y}
            r={safeGeofenceM * svgPxPerM}
            fill="rgba(245, 158, 11, 0.03)"
            stroke="#f59e0b"
            strokeWidth={1.75}
            strokeDasharray="5 3"
          />
          <text
            x={svgPoints.homePos.x + 6}
            y={svgPoints.homePos.y - safeGeofenceM * svgPxPerM + 13}
            fill="#f59e0b"
            fontSize="10"
            fontFamily="monospace"
          >
            GEOFENCE {safeGeofenceM}m
          </text>

          {/* Planned route polyline */}
          {svgPoints.wpProjected.length > 0 && (
            <>
              <line
                x1={svgPoints.homePos.x}
                y1={svgPoints.homePos.y}
                x2={svgPoints.wpProjected[0].x}
                y2={svgPoints.wpProjected[0].y}
                stroke="#38bdf8"
                strokeWidth={1.5}
                strokeDasharray="3 3"
                strokeOpacity={0.75}
              />
              {svgPoints.wpProjected.length >= 2 && (
                <polyline
                  fill="none"
                  stroke="#22d3ee"
                  strokeWidth={2.2}
                  points={svgPoints.wpProjected.map((p) => `${p.x},${p.y}`).join(' ')}
                />
              )}
            </>
          )}

          {/* Flight breadcrumb trail */}
          {svgPoints.trailProjected.length >= 2 && (
            <polyline
              fill="none"
              stroke="#10b981"
              strokeWidth={2.2}
              strokeOpacity={0.9}
              points={svgPoints.trailProjected.map((p) => `${p.x},${p.y}`).join(' ')}
            />
          )}

          {/* Home beacon */}
          <g transform={`translate(${svgPoints.homePos.x}, ${svgPoints.homePos.y})`}>
            <polygon
              points="0,-10 10,0 0,10 -10,0"
              fill="#091512"
              stroke="#10b981"
              strokeWidth={2}
            />
            <text
              x="0"
              y="3.5"
              textAnchor="middle"
              fill="#a7f3d0"
              fontSize="10"
              fontWeight="bold"
              fontFamily="monospace"
            >
              H
            </text>
          </g>

          {/* Waypoint acceptance rings + numbered markers */}
          {svgPoints.wpProjected.map(({ idx, wp, x, y, rPx }) => {
            const isActive = activeWaypointIndex === idx;
            const stroke = isActive ? '#f59e0b' : '#22d3ee';
            return (
              <g key={`wp-${idx}`}>
                <circle
                  cx={x}
                  cy={y}
                  r={rPx}
                  fill={isActive ? 'rgba(245,158,11,0.12)' : 'rgba(34,211,238,0.08)'}
                  stroke={stroke}
                  strokeWidth={1.1}
                />
                <circle
                  cx={x}
                  cy={y}
                  r={11}
                  fill={isActive ? '#291c07' : '#0b131b'}
                  stroke={stroke}
                  strokeWidth={2}
                />
                <text
                  x={x}
                  y={y + 3.5}
                  textAnchor="middle"
                  fill={isActive ? '#fde68a' : '#cffafe'}
                  fontSize="11"
                  fontWeight="bold"
                  fontFamily="monospace"
                >
                  {idx + 1}
                </text>
                <text
                  x={x + 14}
                  y={y + 3}
                  fill="#94a3b8"
                  fontSize="9.5"
                  fontFamily="monospace"
                >
                  {wp.rel_alt_m.toFixed(0)}m
                </text>
              </g>
            );
          })}

          {/* Heading-rotated vehicle symbol */}
          {svgPoints.vehiclePos && (
            <g
              transform={`translate(${svgPoints.vehiclePos.x}, ${svgPoints.vehiclePos.y}) rotate(${svgPoints.vehiclePos.heading})`}
            >
              <polygon
                points="0,-14 10,9 0,4 -10,9"
                fill="#0b1620"
                stroke="#22d3ee"
                strokeWidth={2}
              />
              <circle cx="0" cy="1" r="2.5" fill="#e0f2fe" />
            </g>
          )}
        </svg>
      )}

      {/* Top-Left Tactical Mode & Origin HUD */}
      <div className="pointer-events-none absolute top-2.5 left-2.5 flex flex-wrap items-center gap-2">
        <div className="pointer-events-auto flex items-center gap-2 rounded border border-[#2a3748] bg-[#0f151c]/90 px-2.5 py-1 text-[11px] font-mono-tech text-slate-200">
          <span
            className={`inline-block h-2 w-2 rounded-full ${
              useSvgFallback ? 'bg-amber-400' : 'bg-emerald-400'
            }`}
          />
          <span>{useSvgFallback ? 'TACTICAL SVG (LOCAL)' : 'MAPLIBRE OFFLINE (V8)'}</span>
          {webglCapable && (
            <button
              type="button"
              onClick={() => setUseSvgFallback((v) => !v)}
              className="ml-1 inline-flex items-center gap-1 rounded border border-[#2a3748] bg-[#151e28] px-1.5 py-0.5 text-[10px] text-cyan-300 hover:border-cyan-500/60"
              title="Toggle between MapLibre WebGL and local metric SVG canvas"
            >
              <Layers className="h-3 w-3" />
              {useSvgFallback ? 'WebGL' : 'SVG'}
            </button>
          )}
        </div>

        <div className="rounded border border-[#212c3a] bg-[#0f151c]/90 px-2.5 py-1 text-[11px] font-mono-tech text-slate-300">
          HOME: {formatCoord(safeHomeLat, 'LAT')} · {formatCoord(safeHomeLon, 'LON')} · GF{' '}
          {safeGeofenceM}m
        </div>

        {interactiveAddWaypoint && (
          <div className="flex items-center gap-1.5 rounded border border-amber-500/50 bg-amber-950/70 px-2.5 py-1 text-[11px] font-mono-tech text-amber-300">
            <Crosshair className="h-3.5 w-3.5" />
            <span>CLICK MAP TO PLACE WAYPOINT</span>
          </div>
        )}
      </div>

      {/* Top-Right Map Control Toolbar */}
      <div className="absolute top-2.5 right-2.5 flex items-center gap-1 rounded border border-[#2a3748] bg-[#0f151c]/90 p-1">
        <button
          type="button"
          onClick={handleZoomIn}
          className="rounded p-1.5 text-slate-300 hover:bg-[#151e28] hover:text-cyan-300"
          title="Zoom In"
          aria-label="Zoom In"
        >
          <Plus className="h-3.5 w-3.5" />
        </button>
        <button
          type="button"
          onClick={handleZoomOut}
          className="rounded p-1.5 text-slate-300 hover:bg-[#151e28] hover:text-cyan-300"
          title="Zoom Out"
          aria-label="Zoom Out"
        >
          <Minus className="h-3.5 w-3.5" />
        </button>
        <div className="mx-0.5 h-4 w-px bg-[#212c3a]" />
        <button
          type="button"
          onClick={handleFitArena}
          className="inline-flex items-center gap-1 rounded px-2 py-1 text-[11px] font-mono-tech text-slate-300 hover:bg-[#151e28] hover:text-cyan-300"
          title="Fit Geofence Arena"
        >
          <Maximize2 className="h-3 w-3" />
          FIT
        </button>
        <button
          type="button"
          onClick={handleCenterHome}
          className="inline-flex items-center gap-1 rounded px-2 py-1 text-[11px] font-mono-tech text-emerald-300 hover:bg-[#151e28]"
          title="Center on Home Origin"
        >
          <Home className="h-3 w-3" />
          HOME
        </button>
        <button
          type="button"
          onClick={handleCenterVehicle}
          disabled={!hasVehicle}
          className="inline-flex items-center gap-1 rounded px-2 py-1 text-[11px] font-mono-tech text-cyan-300 hover:bg-[#151e28] disabled:cursor-not-allowed disabled:opacity-40"
          title="Center on Vehicle"
        >
          <LocateFixed className="h-3 w-3" />
          UAV
        </button>
      </div>

      {/* Bottom-Left Coordinate & Cursor HUD */}
      <div className="pointer-events-none absolute bottom-2.5 left-2.5 flex flex-wrap items-center gap-2 rounded border border-[#212c3a] bg-[#0f151c]/90 px-2.5 py-1 text-[11px] font-mono-tech text-slate-300">
        {cursor ? (
          <>
            <span className="text-slate-400">CURSOR</span>
            <span>
              {cursor.lat.toFixed(6)}°, {cursor.lon.toFixed(6)}°
            </span>
            <span className="text-cyan-300">
              N {cursor.northM >= 0 ? '+' : ''}
              {cursor.northM.toFixed(1)}m · E {cursor.eastM >= 0 ? '+' : ''}
              {cursor.eastM.toFixed(1)}m
            </span>
            <span className="text-slate-400">
              RNG {formatDistanceM(cursor.distM)} · BRG {formatBearingDeg(cursor.bearingDeg)}
            </span>
          </>
        ) : (
          <span className="text-slate-400">
            HOVER MAP FOR CURSOR NED · NORTH UP (000°)
          </span>
        )}
      </div>

      {/* Bottom-Right Legend */}
      <div className="pointer-events-none absolute right-2.5 bottom-2.5 hidden items-center gap-3 rounded border border-[#212c3a] bg-[#0f151c]/90 px-2.5 py-1 text-[10px] font-mono-tech text-slate-400 sm:flex">
        <span className="flex items-center gap-1">
          <span className="inline-block h-2 w-2 rotate-45 bg-emerald-400" /> HOME
        </span>
        <span className="flex items-center gap-1">
          <span className="inline-block h-2 w-2 rounded-full bg-cyan-400" /> UAV / ROUTE
        </span>
        <span className="flex items-center gap-1">
          <span className="inline-block h-0.5 w-3 bg-emerald-400" /> TRAIL
        </span>
        <span className="flex items-center gap-1">
          <span className="inline-block h-0.5 w-3 border-t border-dashed border-amber-400" /> GEOFENCE
        </span>
      </div>
    </div>
  );
};
