#!/usr/bin/env node
// Draws the benchmark charts of the "Ground-truth simulation tests" page from the output of the simulation scenarios.
// The scenario tests print one `SCENARIO|...` or `POSE|...` line per run; Gradle stores them in the JUnit XML reports.
// Usage (from docs/, after `./gradlew :lib:testDebugUnitTest --tests '*.simulation.scenarios.*'` in the repository root):
//   node scripts/simulation-benchmark/make-charts.mjs [<test-results-dir>] [<output-dir>]
//     <test-results-dir>  default ../lib/build/test-results/testDebugUnitTest
//     <output-dir>        default modules/ROOT/images/simulation
// It writes one SVG per chart plus results.adoc-ready tables to stdout (paste them in the page when values change).
// Node built-ins only.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'

const resultsDir = process.argv[2] ?? '../lib/build/test-results/testDebugUnitTest'
const outputDir = process.argv[3] ?? 'modules/ROOT/images/simulation'

// The colour follows the processor, never its position in a chart.
const SERIES = {
  relativeGyroscope: { label: 'Relative gyroscope', color: '#2a78d6' },
  // The Kalman series are both the single KalmanAbsoluteAttitudeProcessor: kalmanRelative is useMagnetometer = false
  // (aligned to the truth at the first sample), kalmanAbsolute is useMagnetometer = true. The former
  // KalmanRelativeAttitudeProcessor class no longer exists.
  kalmanRelative: { label: 'Kalman (no magnetometer)', color: '#eb6834' },
  kalmanAbsolute: { label: 'Kalman (magnetometer)', color: '#d6409f' },
  complementaryTILT_AND_HEADING: { label: 'Complementary (heading)', color: '#1baf7a' },
  complementaryTILT_ONLY: { label: 'Complementary (tilt only)', color: '#eda100' },
  relativeGyroscopeEULER: { label: 'Relative gyroscope (Euler)', color: '#7a5bd6' },
  relativeGyroscopeRUNGE_KUTTA: { label: 'Relative gyroscope (Runge-Kutta)', color: '#2a78d6' },
  referenceGyroscope: { label: 'Reference integrator', color: '#e87ba4' },
  poseStatic: { label: 'Static', color: '#2a78d6' },
  poseTranslation: { label: 'Translation and return', color: '#eb6834' },
  poseRotation: { label: 'Translation with rotation', color: '#1baf7a' }
}
const INK = '#0b0b0b'
const MUTED = '#6b6a63'
const GRID = '#e3e2dc'
const SURFACE = '#fcfcfb'
const FONT = 'font-family="system-ui, -apple-system, Segoe UI, Helvetica, Arial, sans-serif"'

export function parseResults (text) {
  const rows = []
  const decoded = text.replaceAll('&gt;', '>').replaceAll('&lt;', '<').replaceAll('&amp;', '&')
  for (const line of decoded.split('\n')) {
    // the first line of a report follows the `<system-out><![CDATA[` prefix on the same line
    const start = line.search(/(SCENARIO|POSE)\|/)
    if (start < 0) continue
    const fields = line.slice(start).trim().split('|')
    if (fields[0] === 'SCENARIO') {
      const row = { kind: 'attitude', scenario: fields[1], rate: parseInt(fields[2]), series: fields[3] }
      for (const f of fields.slice(4)) {
        const [key, value] = f.split('=')
        row[key] = parseFloat(value)
      }
      rows.push(row)
    } else if (fields[0] === 'POSE') {
      // POSE|<scenario>|<start attitude>|<rate> Hz|<attitude source>|key=value|...
      const row = { kind: 'pose', scenario: fields[1], start: fields[2], rate: parseInt(fields[3]), series: fields[4] }
      for (const f of fields.slice(5)) {
        const [key, value] = f.split('=')
        row[key.trim()] = parseFloat(value)
      }
      rows.push(row)
    }
  }
  return rows
}

function niceMax (value) {
  if (!(value > 0)) return 1
  const exponent = Math.pow(10, Math.floor(Math.log10(value)))
  for (const step of [1, 2, 2.5, 5, 10]) {
    if (value <= step * exponent) return step * exponent
  }
  return 10 * exponent
}

function format (value) {
  if (value === 0) return '0'
  if (value >= 100) return value.toFixed(0)
  if (value >= 10) return value.toFixed(1)
  if (value >= 1) return value.toFixed(2)
  return value.toFixed(3)
}

// Grouped vertical bars: one group per entry of `groups`, one bar per series. `value(group, series)` returns a number or
// undefined (no bar). `reference` draws a dashed horizontal line with a label.
export function barChart ({ title, subtitle, unit, groups, series, value, reference }) {
  const width = 760
  const height = 400
  const left = 56
  const right = 16
  const top = 92
  const bottom = 48
  const plotWidth = width - left - right
  const plotHeight = height - top - bottom
  let max = reference?.value ?? 0
  for (const g of groups) for (const s of series) max = Math.max(max, value(g, s) ?? 0)
  const yMax = niceMax(max * 1.05)
  const y = v => top + plotHeight - (v / yMax) * plotHeight
  const groupWidth = plotWidth / groups.length
  const barWidth = Math.min(28, (groupWidth - 24) / series.length - 2)
  const out = []
  out.push(`<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${width} ${height}" width="${width}" height="${height}" role="img" aria-label="${title}">`)
  out.push(`<rect width="${width}" height="${height}" fill="${SURFACE}"/>`)
  out.push(`<text x="${left}" y="24" ${FONT} font-size="15" font-weight="600" fill="${INK}">${title}</text>`)
  out.push(`<text x="${left}" y="42" ${FONT} font-size="12" fill="${MUTED}">${subtitle}</text>`)
  // legend
  let lx = left
  for (const s of series) {
    out.push(`<rect x="${lx}" y="56" width="10" height="10" rx="2" fill="${SERIES[s].color}"/>`)
    out.push(`<text x="${lx + 15}" y="65" ${FONT} font-size="12" fill="${INK}">${SERIES[s].label}</text>`)
    lx += 15 + SERIES[s].label.length * 6.6 + 18
  }
  // grid and axis
  for (let i = 0; i <= 5; i++) {
    const v = (yMax * i) / 5
    out.push(`<line x1="${left}" x2="${width - right}" y1="${y(v)}" y2="${y(v)}" stroke="${GRID}" stroke-width="1"/>`)
    out.push(`<text x="${left - 8}" y="${y(v) + 4}" ${FONT} font-size="11" text-anchor="end" fill="${MUTED}">${format(v)}</text>`)
  }
  out.push(`<text x="${left - 44}" y="${top - 10}" ${FONT} font-size="11" fill="${MUTED}">${unit}</text>`)
  // bars
  groups.forEach((g, gi) => {
    const start = left + gi * groupWidth + (groupWidth - series.length * (barWidth + 2)) / 2
    series.forEach((s, si) => {
      const v = value(g, s)
      if (v === undefined || Number.isNaN(v)) return
      const x = start + si * (barWidth + 2)
      // a value that rounds to no height still gets a 2 px stub, so "zero error" differs from "not run"
      const h = Math.max(2, top + plotHeight - y(v))
      const r = Math.min(4, h, barWidth / 2)
      const yTop = top + plotHeight - h
      out.push(`<path d="M${x},${top + plotHeight} V${yTop + r} Q${x},${yTop} ${x + r},${yTop} H${x + barWidth - r} Q${x + barWidth},${yTop} ${x + barWidth},${yTop + r} V${top + plotHeight} Z" fill="${SERIES[s].color}"><title>${g.label} · ${SERIES[s].label}: ${format(v)} ${unit}</title></path>`)
    })
    out.push(`<text x="${left + gi * groupWidth + groupWidth / 2}" y="${top + plotHeight + 18}" ${FONT} font-size="12" text-anchor="middle" fill="${INK}">${g.label}</text>`)
    if (g.note) {
      out.push(`<text x="${left + gi * groupWidth + groupWidth / 2}" y="${top + plotHeight + 33}" ${FONT} font-size="11" text-anchor="middle" fill="${MUTED}">${g.note}</text>`)
    }
  })
  out.push(`<line x1="${left}" x2="${width - right}" y1="${top + plotHeight}" y2="${top + plotHeight}" stroke="${MUTED}" stroke-width="1"/>`)
  if (reference) {
    out.push(`<line x1="${left}" x2="${width - right}" y1="${y(reference.value)}" y2="${y(reference.value)}" stroke="${INK}" stroke-width="1" stroke-dasharray="4 3"/>`)
    out.push(`<text x="${left + 6}" y="${y(reference.value) - 5}" ${FONT} font-size="11" fill="${INK}">${reference.label}</text>`)
  }
  out.push('</svg>')
  return out.join('\n') + '\n'
}

function table (title, header, lines) {
  const cols = header.map(() => '1').join(',')
  return `.${title}\n[cols="${cols}",options="header"]\n|===\n|${header.join(' |')}\n\n${lines.map(l => '|' + l.join(' |')).join('\n')}\n|===\n`
}

function main () {
  let text = ''
  for (const file of readdirSync(resultsDir)) {
    if (/simulation\.scenarios\..*\.xml$/.test(file)) text += readFileSync(join(resultsDir, file), 'utf8')
  }
  const rows = parseResults(text)
  if (rows.length === 0) {
    console.error(`No SCENARIO or POSE lines found in ${resultsDir}; run the scenario tests first.`)
    process.exit(1)
  }
  const find = (scenario, rate, series) => rows.find(r => r.scenario === scenario && r.rate === rate && (r.series === series || (series === 'relativeGyroscope' && r.series === 'relativeGyroscopeRUNGE_KUTTA')))
  mkdirSync(outputDir, { recursive: true })
  const tables = []

  // 1. ideal sensors, 200 Hz
  const processors = ['relativeGyroscope', 'kalmanRelative', 'kalmanAbsolute', 'complementaryTILT_AND_HEADING', 'complementaryTILT_ONLY']
  const ideal = [
    { key: 'staticFlat', label: 'Static flat' },
    { key: 'staticYaw90', label: 'Static yaw 90°' },
    { key: 'translation', label: 'Translation' },
    { key: 'tremor', label: 'Tremor' },
    { key: 'rotation-x', label: 'Rotation x' },
    { key: 'rotation-y', label: 'Rotation y' },
    { key: 'rotation-z', label: 'Rotation z' }
  ]
  writeFileSync(join(outputDir, 'attitude-ideal-200hz.svg'), barChart({
    title: 'Maximum attitude error with ideal sensors, 200 Hz',
    subtitle: 'Lower is better. A stub at the baseline means an error below 0.01°.',
    unit: 'degrees',
    groups: ideal,
    series: processors,
    value: (g, s) => find(g.key, 200, s)?.max,
    reference: { value: 2, label: '2° target of issue #14' }
  }))
  tables.push(table('Maximum attitude error with ideal sensors at 200 Hz, in degrees',
    ['Scenario', ...processors.map(p => SERIES[p].label)],
    ideal.map(g => [g.label, ...processors.map(p => format(find(g.key, 200, p)?.max ?? NaN))])))

  // 2. tremor against the sample rate
  const rates = [50, 200, 500].map(r => ({ key: r, label: `${r} Hz` }))
  const tremorSeries = ['relativeGyroscopeEULER', 'relativeGyroscopeRUNGE_KUTTA', 'referenceGyroscope', 'kalmanRelative', 'kalmanAbsolute', 'complementaryTILT_AND_HEADING']
  writeFileSync(join(outputDir, 'tremor-by-rate.svg'), barChart({
    title: 'Hand-held tremor: maximum attitude error against the sample rate',
    subtitle: 'A correct integrator improves with the rate. The relative gyroscope processor stops improving.',
    unit: 'degrees',
    groups: rates,
    series: tremorSeries,
    value: (g, s) => find('tremor', g.key, s)?.max
  }))
  tables.push(table('Maximum attitude error under hand-held tremor, in degrees',
    ['Rate', ...tremorSeries.map(p => SERIES[p].label)],
    rates.map(g => [g.label, ...tremorSeries.map(p => format(find('tremor', g.key, p)?.max ?? NaN))])))

  // 3. typical phone errors
  const typical = [
    { key: 'typicalStatic', label: 'Static flat' },
    { key: 'typicalTremor', label: 'Hand-held tremor' }
  ]
  const typicalSeries = ['kalmanRelative', 'kalmanAbsolute', 'complementaryTILT_AND_HEADING', 'complementaryTILT_ONLY']
  writeFileSync(join(outputDir, 'typical-phone-200hz.svg'), barChart({
    title: 'Maximum attitude error with typical phone sensor errors, 200 Hz, 10 s',
    subtitle: 'Uncalibrated bias, scale, cross-coupling and noise. The heading mode error is the magnetometer bias.',
    unit: 'degrees',
    groups: typical,
    series: typicalSeries,
    value: (g, s) => find(g.key, 200, s)?.max,
    reference: { value: 2, label: '2° target of issue #14' }
  }))
  tables.push(table('Typical phone sensor errors at 200 Hz: maximum error and noise at rest, in degrees',
    ['Scenario', ...typicalSeries.flatMap(p => [`${SERIES[p].label} max`, `${SERIES[p].label} noise`])],
    typical.map(g => [g.label, ...typicalSeries.flatMap(p => [format(find(g.key, 200, p)?.max ?? NaN), format(find(g.key, 200, p)?.noise ?? NaN)])])))

  // 4. pose position error: worst case over the start attitudes, per scenario, rate and attitude source
  const poseScenarios = { poseStatic: 'static', poseTranslation: 'translationAndReturn', poseRotation: 'translationWithRotation' }
  const poseSeries = Object.keys(poseScenarios)
  const poseWorst = (series, rate, source, key) => {
    const values = rows
      .filter(r => r.kind === 'pose' && r.scenario === poseScenarios[series] && r.rate === rate && r.series === source)
      .map(r => r[key])
    return values.length > 0 ? Math.max(...values) : undefined
  }
  writeFileSync(join(outputDir, 'pose-position.svg'), barChart({
    title: 'Local pose: maximum position error in 10 s, ideal sensors, complementary attitude',
    subtitle: 'Worst start attitude. With the true attitude every bar is below 0.2 mm: the error is the attitude source.',
    unit: 'meters',
    groups: rates,
    series: poseSeries,
    value: (g, s) => poseWorst(s, g.key, 'complementary', 'position error max')
  }))
  const millimeters = v => v === undefined ? 'NaN' : (v * 1000).toFixed(3)
  tables.push(table('Local pose with the true attitude: maximum position error in millimeters (worst start attitude)',
    ['Rate', ...poseSeries.map(p => SERIES[p].label)],
    rates.map(g => [g.label, ...poseSeries.map(p => millimeters(poseWorst(p, g.key, 'trueAttitude', 'position error max')))])))
  tables.push(table('Local pose with the complementary attitude source: maximum position error in meters and maximum velocity error in m/s (worst start attitude)',
    ['Rate', ...poseSeries.flatMap(p => [`${SERIES[p].label} position`, `${SERIES[p].label} velocity`])],
    rates.map(g => [g.label, ...poseSeries.flatMap(p => [format(poseWorst(p, g.key, 'complementary', 'position error max') ?? NaN), format(poseWorst(p, g.key, 'complementary', 'velocity error max') ?? NaN)])])))

  console.log(tables.join('\n'))
}

if (import.meta.url === `file://${process.argv[1]}`) main()
