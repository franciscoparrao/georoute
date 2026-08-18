# georoute — Routing y accesibilidad sobre redes (Rust, "OSRM/r5 lite")

> **Estado:** v0.1 MVP funcional (2026-06-27). Workspace Rust con core + CLI,
> 16 tests verdes, clippy limpio, validado end-to-end sobre PBF real.
> Creado como IDEA 2026-06-10.
> Familia de motores Rust del autor: SurtGIS, Hydroflux, Smelt, Anvil, Cantus, Criterium.
> Doc madre: `~/proyectos/ideas-motores-rust.md` (idea J1).

## Qué es
Motor de análisis de redes sobre datos OSM: ruta más corta, isócronas y
accesibilidad a servicios (salud, escuelas), con foco en equidad territorial.

## El gap que llena
Eje redes/accesibilidad ausente. El campo es **OSRM/Valhalla** (C++, pesado de
montar), r5/r5py, networkx (lento). Encaja con tus proyectos sociales (JUNAEB,
salud, admisión) y equidad en Chile.

## Alcance MVP (v0.1)
- [x] Parser de red OSM (PBF) a grafo enrutable. (`osm.rs`, two-pass → CSR)
- [x] Dijkstra/A* con perfiles (auto, caminata). (`algo/`, `profile.rs`)
- [x] Isócronas (polígonos de tiempo de viaje). (`isochrone.rs`, convex hull → GeoJSON)
- [x] Matriz origen-destino y métricas de accesibilidad (2SFCA). (`accessibility.rs`, Rayon)
- [x] (v0.2) Turn restrictions: `no_*`/`only_*` via-node, búsqueda edge-based
      turn-aware (`restriction.rs`, `algo/turn.rs`). 5162 restricciones en Santiago;
      cambia 28.8% de rutas urbanas cortas. Paridad OSRM validada (PARITY.md).
- [x] (v0.2) Spatial index (grilla) + edge snapping (`index.rs`, `algo/snap.rs`):
      snap a arista con proyección, ruteo mid-edge multi-source/target. ~700× más
      rápido que el escaneo O(n); paridad OSRM p90 11→7%, ±5% 48→52/58.
- [x] (v0.2) Distance-weighted mode (`--metric time|distance`, `algo/snap.rs::Metric`):
      ruteo por largo; habilita paridad de topología pura vs OSRM = 0.14% mediano,
      p90 1.9% (ambos minimizan distancia, sin factor velocidad).
- [x] (v0.2) Contraction Hierarchies (`ch.rs`): contracción con witness search +
      orden lazy por edge-difference, query bidireccional, unpacking de shortcuts.
      Santiago: 182× más rápido que Dijkstra (93ms→0.5ms), 500/500 correctos vs
      Dijkstra. CLI `ch` (build+save .chg) y `route --ch`. CH es turn-agnostic.
- [x] (v0.2) Turn-aware CH (edge-based, `ch.rs::TurnCh`): grafo expandido
      (nodo=arista dirigida, transición=giro permitido) + reuso de Ch node-based.
      Validado vs route_snapped turn-aware (test diferencial con restricción).
      CLI `ch --turns` y `route --ch` auto-detecta (StoredCh enum). Bug encontrado
      y corregido en turn_search: no chequeaba nodo-semilla como destino.
- [x] (v0.2) Transporte público GTFS + RAPTOR (`transit.rs`): parser GTFS
      (stops/trips/stop_times/calendar+calendar_dates), Timetable por fecha de
      servicio, RAPTOR earliest-arrival con transbordos a pie. CLI `transit`
      (isócrona de transporte público → GeoJSON). Acceso por caminata recta.
- [x] (v0.2) Multimodal puerta-a-puerta (`multimodal.rs`): walk (red calles) →
      transit (RAPTOR) → walk, como una caminata multi-fuente final sembrada en
      el origen + cada parada alcanzada. `one_to_all_multi`, `Timetable::from_raw`.
      CLI `multimodal` (tiempo A→B o isócrona GeoJSON). Toma el mín walk-only vs transit.
- [x] (v0.2) Reconstrucción de itinerario multimodal: RAPTOR con punteros de
      viaje (`raptor_journey`, `Journey::trace`, `StopLeg`); `Multimodal::itinerary`
      ensambla piernas Walk/Ride/Transfer. CLI `multimodal --to` da JSON de piernas
      con paradas y horarios. Fallback a caminata si el "viaje" no tiene Ride.
- [x] (v0.2) 2SFCA multimodal (`Multimodal::two_sfca`): catchments por tiempo
      door-to-door en transporte público (reusa reachability por oferta, paralelo
      con Rayon). CLI `access --gtfs --date --departure`. Búsqueda desde la oferta.
- [x] (v0.2) GTFS-Realtime OPCIONAL tras feature `gtfs-rt` (`rt.rs`): decoder
      protobuf hecho a mano (sin prost/protoc/red, 0 deps extra). Timetable::
      apply_realtime aplica TripUpdates (atrasos propagados, cancelaciones).
      CLI `transit/multimodal --rt feed.pb`. Offline by default: el usuario
      provee el .pb. Validado: bus atrasado → RAPTOR rerutea a pie.
- [x] (v0.2) E2SFCA decaimiento gaussiano/lineal (`accessibility.rs::Decay`,
      `two_sfca_decay`); CLI `access --decay`. También en multimodal.
- [x] (v0.2) Isócronas de borde cóncavo (`geo.rs::concave_hull_grid`); CLI
      `isochrone --concave <metros>` → MultiPolygon GeoJSON.
- [x] (v0.2) Geocoding dirección→coordenada (`geocode.rs`): segunda pasada
      sobre el PBF recogiendo `addr:*`, POIs con nombre y nombres de calle
      (routing los descarta). Gazetteer `.gaz` = índice invertido + grilla para
      reverse. Normalización chilena (`Av.`/`Avda.`→avenida, `Gral.`→general,
      folding de tildes/ñ, marcador `N°`). Bolsas de tokens separadas para
      calle-vs-comuna (Providencia/Vitacura son ambas cosas). Clustering
      espacial de calles homónimas (`STREET_MERGE_M`). CLI `geocode
      build|query|reverse`; server `GET /geocode` y `GET /reverse` tras
      `--gazetteer`. `gazetteer_from_records` para indexar datos propios.
      RM: 363.483 entradas (278k direcciones, 30k lugares, 55k calles), 5 s.
- [ ] (v0.2) rRAPTOR (dirección demanda→oferta); PyO3 + WASM;
      mejorar orden contracción CH; GTFS-RT pull por red opcional;
      interpolación de numeración en calles (hoy cae al número mapeado más
      cercano) y geocoding fuzzy (hoy exige coincidencia exacta de token).

## Arquitectura tentativa
- `georoute-core`: grafo, algoritmos de caminos, isócronas.
- `georoute-cli`: binario `georoute` (build/route/isochrone/matrix/access/ch/geocode).
- `georoute-server`: binario HTTP (axum) que precarga grafo+CH+gazetteer y sirve
  JSON (/route /isochrone /matrix /access /geocode /reverse /health). Pool de
  ChScratch para concurrencia.

## Consumidores externos de la API
`~/proyectos/prospeccion_market` (crate `prospector-enrich`, `src/georoute.rs`)
usa `/isochrone`, `/matrix` y `/access` con un `GeorouteClient`. **Avisar antes
de cambiar formato de coordenadas (`lon,lat`), nombres de campo o unidades
(minutos) en esos tres.** Notas de integración vigentes:
- `/access` descarta en silencio los puntos que no snapean dentro de `max_snap`
  (default 2000 m), así que la respuesta **no está alineada por índice** con el
  request — hay que re-matchear por `lon`/`lat` (se devuelve la coord original).
- `/matrix` snapea con `INFINITY`: nunca dropea (sí alineado por índice), pero
  tampoco avisa si un punto está lejísimos de la red.
- Topes: `MAX_SEARCH_SOURCES=2000`, `MAX_MATRIX_CELLS=1_000_000` (respuesta de
  /matrix), `MAX_ACCESS_CELLS=20_000_000` (scratch de /access — más laxo a
  propósito: la RM tiene ~50k manzanas), `MAX_ISOCHRONE_CUTOFFS=50`,
  `MAX_GEOCODE_LIMIT=50`, `MAX_REVERSE_M=20_000`.
- El CH **solo** acelera `/route`; `/matrix`, `/isochrone` y `/access` corren
  Dijkstra plano.
- Targets pendientes: Python (PyO3) + WASM.
- Salidas vectoriales/raster integrables con SurtGIS.

## Validación / paridad numérica
Cross-check tiempos/rutas contra **OSRM** en un área acotada.

## Venue objetivo
**Transactions in GIS** o **Computers, Environment and Urban Systems**.

## Conexiones con tu ecosistema
- Proyectos sociales (JUNAEB, salud, admisión) como casos de uso reales.
- **esda-rs**: análisis espacial de los resultados de accesibilidad.

## Próximos pasos al retomar
1. Parsear un PBF chico a grafo y correr Dijkstra.
2. Generar isócronas + 2SFCA a hospitales en una comuna.
3. Validar contra OSRM antes de optimizar (CH).
