// node tools/engine_designer/test.js   (run from the repo root)
const fs = require('fs');
const path = require('path');
const D = require('./core.js');

const dir = path.join(__dirname, '../../assets/engines/atg-video-2');
const files = fs.readdirSync(dir).filter(f => /^\d\d_.*\.mr$/.test(f));
let bad = 0;
const check = (ok, msg, extra = '') => { if (!ok) bad++; console.log((ok ? 'ok   ' : 'FAIL ') + msg + (extra ? '  ' + extra : '')); };

for (const f of files) {
    const text = fs.readFileSync(path.join(dir, f), 'utf8');
    const doc = D.parse(text);
    check(D.apply(text, doc, {}) === text, `${f}: no change leaves the script byte-identical`, `${doc.fields.length} fields`);
    const same = {};
    doc.fields.forEach(x => { same[x.id] = x.value; });
    const re = D.parse(D.apply(text, doc, same));
    check(re.fields.length === doc.fields.length && re.fields.every((x, i) => x.value === doc.fields[i].value && x.key === doc.fields[i].key),
        `${f}: rewriting every field with its own value keeps every parsed value`);
    const t = D.timing(text);
    if (t) check(D.timing(D.withTiming(text, t.points)).points.length === t.points.length, `${f}: timing table round trip`, `${t.points.length} points`);
}

// simple mode on the default engine: displacement and redline do what they say
const text = fs.readFileSync(path.join(dir, '02_subaru_ej25_uh.mr'), 'utf8');
const doc = D.parse(text);
const d0 = D.displacementL(doc), cr0 = D.compressionRatio(doc);
check(Math.abs(d0 - 2.457) < 0.02, 'EJ25 displacement read as 2.46 L', d0.toFixed(3));
for (const target of [1.6, 3.5]) {
    const out = D.simple(doc, { displacementL: target, redlineRpm: 7200, camBias: 0.5, headerScale: 1.2, headerMode: 'template', ecuStyle: 'sport' });
    const d = D.parse(out);
    check(Math.abs(D.displacementL(d) / target - 1) < 0.005, `simple: displacement ${target} L reached`, D.displacementL(d).toFixed(3));
    check(Math.abs(D.compressionRatio(d) - cr0) < 0.01, `simple: compression ratio kept`, D.compressionRatio(d).toFixed(2));
    check(D.parse(out).fields.find(x => x.key === 'redline').value === 7200, 'simple: redline set');
    check(D.parse(out).fields.find(x => x.key === 'rev_limit').value === 7200 + 300 + 400, 'simple: sport limiter = redline + gap + 400');
    check(D.timing(out).points[2].deg === D.timing(text).points[2].deg + 3, 'simple: sport timing +3 deg');
}
// runner cross sections are a product of two literals: the area must scale like the displacement^(2/3)
const area = d => d.fields.filter(x => x.key === 'intake_runner_cross_section_area').reduce((a, x) => a * D.si(x), 1);
const dBig = D.parse(D.simple(doc, { displacementL: 3.5 }));
const areaRatio = area(dBig) / area(doc);
check(Math.abs(areaRatio - Math.pow(3.5 / d0, 2 / 3)) < 1e-6, 'simple: runner cross-section area scales like s^2', areaRatio.toFixed(4));
const eq = D.parse(D.simple(doc, { headerMode: 'equal' }));
const lens = eq.fields.filter(x => x.key === 'primary_length').map(x => D.si(x));
check(Math.max(...lens) - Math.min(...lens) < 1e-4, 'simple: equal headers equalise the primary lengths', lens.map(v => v.toFixed(3)).join(' '));
console.log(bad ? `${bad} FAILED` : 'ALL OK');
process.exit(bad ? 1 : 0);
