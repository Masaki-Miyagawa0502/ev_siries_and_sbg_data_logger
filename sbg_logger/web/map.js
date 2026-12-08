"use strict";

const map = L.map("map", { zoomControl: true }).setView([35.681236, 139.767125], 16);
const sensors = new Map();
const maxTrackPoints = 100000;

const baseLayers = {
  osm: L.tileLayer("https://tile.openstreetmap.org/{z}/{x}/{y}.png", {
    maxZoom: 19,
    attribution: "&copy; OpenStreetMap contributors"
  }),
  satellite: L.tileLayer(
    "https://services.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
    {
      maxZoom: 19,
      attribution: "Sources: Esri and data providers"
    }
  )
};

let activeBaseLayer = baseLayers.osm;
let primarySensorName = null;
let autoFollow = true;
let primarySensorCentered = false;
activeBaseLayer.addTo(map);

function triangleIcon(color, headingDeg) {
  return L.divIcon({
    className: "sensor-marker",
    iconSize: [28, 28],
    iconAnchor: [14, 14],
    html: `<svg class="sensor-triangle" style="transform:rotate(${headingDeg}deg)" viewBox="0 0 28 28" aria-hidden="true">
      <polygon points="14,1 3,25 14,20 25,25" fill="${color}" stroke="#ffffff" stroke-width="2"/>
    </svg>`
  });
}

function ensureSensor(name, color) {
  if (sensors.has(name)) {
    return sensors.get(name);
  }
  const track = L.polyline([], { color: color, weight: 3, opacity: 0.9 }).addTo(map);
  const sensor = {
    color: color,
    track: track,
    marker: null,
    visible: true,
    lastTrackPoint: null,
    lastTrackTimeMs: 0
  };
  sensors.set(name, sensor);
  return sensor;
}

function distanceMeters(a, b) {
  return map.distance(L.latLng(a[0], a[1]), L.latLng(b[0], b[1]));
}

window.addSensor = function(name, color) {
  ensureSensor(name, color);
};

window.setPrimarySensor = function(name) {
  primarySensorName = name;
  primarySensorCentered = false;
};

window.setAutoFollow = function(enabled) {
  autoFollow = enabled;
};

window.updateSensor = function(name, color, latitude, longitude, headingDeg, timestampMs) {
  if (!Number.isFinite(latitude) || !Number.isFinite(longitude) ||
      Math.abs(latitude) > 90 || Math.abs(longitude) > 180 ||
      (latitude === 0 && longitude === 0)) {
    return;
  }
  const sensor = ensureSensor(name, color);
  const latLng = [latitude, longitude];
  if (sensor.marker === null) {
    sensor.marker = L.marker(latLng, {
      icon: triangleIcon(sensor.color, headingDeg),
      title: name,
      keyboard: false
    });
    if (sensor.visible) {
      sensor.marker.addTo(map);
    }
  } else {
    sensor.marker.setLatLng(latLng);
    sensor.marker.setIcon(triangleIcon(sensor.color, headingDeg));
  }

  const shouldAppend = sensor.lastTrackPoint === null ||
    distanceMeters(sensor.lastTrackPoint, latLng) >= 0.05 ||
    timestampMs - sensor.lastTrackTimeMs >= 1000;
  if (shouldAppend) {
    sensor.track.addLatLng(latLng);
    sensor.lastTrackPoint = latLng;
    sensor.lastTrackTimeMs = timestampMs;
    const points = sensor.track.getLatLngs();
    if (points.length > maxTrackPoints) {
      sensor.track.setLatLngs(points.slice(points.length - maxTrackPoints));
    }
  }

  if (name === primarySensorName && (!primarySensorCentered || autoFollow)) {
    map.setView(latLng, Math.max(map.getZoom(), 17), { animate: false });
    primarySensorCentered = true;
  }
};

window.setSensorVisible = function(name, visible) {
  const sensor = sensors.get(name);
  if (!sensor) return;
  sensor.visible = visible;
  if (visible) {
    if (!map.hasLayer(sensor.track)) sensor.track.addTo(map);
    if (sensor.marker && !map.hasLayer(sensor.marker)) sensor.marker.addTo(map);
  } else {
    if (map.hasLayer(sensor.track)) map.removeLayer(sensor.track);
    if (sensor.marker && map.hasLayer(sensor.marker)) map.removeLayer(sensor.marker);
  }
};

window.resetSensorTrack = function(name) {
  const sensor = sensors.get(name);
  if (!sensor) return;
  sensor.track.setLatLngs([]);
  sensor.lastTrackPoint = null;
  sensor.lastTrackTimeMs = 0;
};

window.resetAllTracks = function() {
  sensors.forEach((sensor) => {
    sensor.track.setLatLngs([]);
    sensor.lastTrackPoint = null;
    sensor.lastTrackTimeMs = 0;
  });
};

window.setBaseLayer = function(name) {
  if (!baseLayers[name] || baseLayers[name] === activeBaseLayer) return;
  map.removeLayer(activeBaseLayer);
  activeBaseLayer = baseLayers[name];
  activeBaseLayer.addTo(map);
};

window.fitAllTracks = function() {
  const bounds = L.latLngBounds([]);
  sensors.forEach((sensor) => {
    if (sensor.visible) {
      sensor.track.getLatLngs().forEach((point) => bounds.extend(point));
      if (sensor.marker) bounds.extend(sensor.marker.getLatLng());
    }
  });
  if (bounds.isValid()) map.fitBounds(bounds, { padding: [30, 30], maxZoom: 18 });
};
