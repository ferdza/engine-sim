// Engine/ECU designer core: parses an engine-sim .mr script into editable numeric fields and rewrites it.
// Works in node (tests) and in the browser (engine_designer.html). No dependencies.
// shortcut: edits the numbers of an existing engine script (layout, cylinder count and firing order stay those of the
// template); a from-scratch layout generator is the next step.
(function (root) {
    const UNIT_SI = { mm: 1e-3, cm: 1e-2, m: 1, inch: 0.0254, foot: 0.3048, thou: 2.54e-5, g: 1e-3, kg: 1, lb: 0.45359237,
        cc: 1e-6, L: 1e-3, cm2: 1e-4, m2: 1, deg: Math.PI / 180, rpm: 2 * Math.PI / 60, lb_ft: 1.3558179483314004, Nm: 1 };

    // A field is one editable numeric literal: `key: 79 * units.mm`, `label stroke(79 * units.mm)` or `key: 0.16`.
    function parse(text) {
        const fields = [];
        const lines = text.split('\n');
        let off = 0, section = '(fichier)';
        lines.forEach((line, ln) => {
            const m = /^\s*(?:private |public )?node\s+(\w+)/.exec(line);
            if (m) section = m[1];
            const used = [];
            // number * units.X, only when it starts an expression (not the 2nd factor of a product)
            const re = /(?:([A-Za-z_]\w*)\s*[:(]\s*|,\s*)?(-?\d+(?:\.\d+)?)\s*\*\s*units\.(\w+)/g;
            let r;
            while ((r = re.exec(line))) {
                const numStart = r.index + r[0].indexOf(r[2], r[1] ? r[1].length : 0);
                const before = line.slice(0, numStart).trimEnd();
                if (/[*\/+-]$/.test(before) && !/[:(,]\s*-$/.test(before)) continue;   // inside a larger expression
                fields.push({ key: r[1] || null, value: parseFloat(r[2]), unit: r[3], start: off + numStart,
                    end: off + numStart + r[2].length, line: ln, section, text: line.trim() });
                used.push([numStart, numStart + r[2].length]);
            }
            // plain numbers: `limiter_duration: 0.16`
            const pr = /\b([A-Za-z_]\w*)\s*:\s*(-?\d+(?:\.\d+)?)(?=\s*[,)]|\s*;?\s*$)/g;
            while ((r = pr.exec(line))) {
                const numStart = r.index + r[0].indexOf(r[2], r[1].length);
                if (used.some(u => numStart >= u[0] && numStart < u[1])) continue;
                fields.push({ key: r[1], value: parseFloat(r[2]), unit: null, start: off + numStart,
                    end: off + numStart + r[2].length, line: ln, section, text: line.trim() });
            }
            // carburettor flow constants: k_carb(400.0)
            const cr = /([A-Za-z_]\w*)\s*:\s*k_carb\(\s*(\d+(?:\.\d+)?)\s*\)/g;
            while ((r = cr.exec(line))) {
                const numStart = r.index + r[0].lastIndexOf(r[2]);
                fields.push({ key: r[1], value: parseFloat(r[2]), unit: 'scfm', start: off + numStart,
                    end: off + numStart + r[2].length, line: ln, section, text: line.trim() });
            }
            off += line.length + 1;
        });
        fields.sort((a, b) => a.start - b.start);
        fields.forEach((f, i) => { f.id = i; });
        return { text, fields, cylinders: (text.match(/\.add_cylinder\(/g) || []).length };
    }

    const fmt = v => (Math.abs(v) >= 1000 || Number.isInteger(v)) ? String(Math.round(v * 1e6) / 1e6) : String(+v.toPrecision(10));

    // changes: { fieldId: newValue }  ->  new script text
    function apply(text, doc, changes) {
        const ids = Object.keys(changes).map(Number).filter(i => doc.fields[i] && changes[i] !== doc.fields[i].value)   // untouched literals keep their exact text
            .sort((a, b) => doc.fields[b].start - doc.fields[a].start);
        let out = text;
        ids.forEach(i => { const f = doc.fields[i]; out = out.slice(0, f.start) + fmt(changes[i]) + out.slice(f.end); });
        return out;
    }

    const all = (doc, key) => doc.fields.filter(f => f.key === key);
    const first = (doc, key) => all(doc, key)[0];
    const si = f => f.value * (UNIT_SI[f.unit] || 1);

    function displacementL(doc) {
        const b = first(doc, 'bore'), s = first(doc, 'stroke');
        if (!b || !s) return NaN;
        return doc.cylinders * Math.PI / 4 * si(b) ** 2 * si(s) * 1000;
    }

    function compressionRatio(doc) {
        const c = first(doc, 'chamber_volume'), b = first(doc, 'bore'), s = first(doc, 'stroke');
        if (!c || !b || !s) return NaN;
        const vd = Math.PI / 4 * si(b) ** 2 * si(s);
        return 1 + vd / si(c);
    }

    // ---- ignition timing table (the ECU's main map) ----
    const TIMING_RE = /(function\s+timing_curve\([^)]*\)\s*\n\s*timing_curve)((?:\s*\.add_sample\([^)]*\))+)/;
    function timing(text) {
        const m = TIMING_RE.exec(text);
        if (!m) return null;
        const pts = [...m[2].matchAll(/\.add_sample\(\s*(-?[\d.]+)\s*\*\s*units\.rpm\s*,\s*(-?[\d.]+)\s*\*\s*units\.deg\s*\)/g)]
            .map(p => ({ rpm: parseFloat(p[1]), deg: parseFloat(p[2]) }));
        return { points: pts, start: m.index, end: m.index + m[0].length, head: m[1] };
    }
    function withTiming(text, points) {
        const t = timing(text);
        if (!t) return text;
        const body = points.slice().sort((a, b) => a.rpm - b.rpm)
            .map(p => `\n        .add_sample(${fmt(p.rpm)} * units.rpm, ${fmt(p.deg)} * units.deg)`).join('');
        return text.slice(0, t.start) + t.head + body + text.slice(t.end);
    }

    // ---- SIMPLE mode: a few high-level knobs derived from the template ----
    // p: { displacementL, redlineRpm, camBias [-1..1], headerScale, headerMode: 'template'|'equal', ecuStyle: 'eco'|'standard'|'sport' }
    function simple(doc, p) {
        const ch = {};
        const set = (f, v) => { if (f) ch[f.id] = v; };
        const d0 = displacementL(doc);
        const s = p.displacementL && d0 ? Math.cbrt(p.displacementL / d0) : 1;
        ['stroke', 'bore', 'rod_length', 'compression_height', 'lift', 'base_radius_none'].forEach(k => all(doc, k).forEach(f => set(f, f.value * s)));
        ['chamber_volume', 'intake_runner_volume', 'exhaust_runner_volume', 'plenum_volume', 'rod_mass', 'crank_mass'].forEach(k =>
            all(doc, k).forEach(f => set(f, f.value * s ** 3)));
        all(doc, 'plenum_cross_section_area').forEach(f => set(f, f.value * s * s));
        ['intake_flow_rate', 'runner_flow_rate', 'outlet_flow_rate', 'primary_flow_rate'].forEach(k => all(doc, k).forEach(f => set(f, f.value * s ** 3)));
        all(doc, 'flow_attenuation').forEach(f => set(f, f.value * s * s));   // port flow ~ valve area
        all(doc, 'lift_scale').forEach(f => set(f, f.value * s));
        // runner cross sections are products of two literals on one line: scale every factor
        doc.fields.filter(f => /cross_section_area/.test(f.text) && f.key !== 'plenum_cross_section_area' && f.unit).forEach(f => set(f, f.value * s * s));   // the second factor is not editable, so the first carries the whole area ratio

        const bias = p.camBias || 0;
        all(doc, 'duration_at_50_thou').forEach(f => set(f, f.value + 20 * bias));

        const hs = p.headerScale || 1;
        const prim = all(doc, 'primary_length');
        const meanSi = prim.length ? prim.reduce((a, f) => a + si(f), 0) / prim.length : 0;
        prim.forEach(f => set(f, p.headerMode === 'equal' ? meanSi * hs / (UNIT_SI[f.unit] || 1) : f.value * hs));
        all(doc, 'primary_tube_length').forEach(f => set(f, f.value * hs));

        const rl = first(doc, 'redline'), lim = first(doc, 'rev_limit');
        const gap = rl && lim ? lim.value - rl.value : 300;
        const style = { eco: { deg: -4, over: 100 }, standard: { deg: 0, over: 0 }, sport: { deg: 3, over: 400 } }[p.ecuStyle || 'standard'];
        if (p.redlineRpm && rl) {
            set(rl, p.redlineRpm);
            if (lim) set(lim, p.redlineRpm + gap + style.over);
        } else if (lim && style.over) set(lim, lim.value + style.over);

        let text = apply(doc.text, doc, ch);
        const t = timing(text);
        if (t && style.deg) text = withTiming(text, t.points.map(q => ({ rpm: q.rpm, deg: Math.max(0, q.deg + style.deg) })));
        return text;
    }

    // ---- MEDIUM mode: curated groups of fields (shown only when present in the template) ----
    const MEDIUM = [
        { title: 'Bloc', keys: ['bore', 'stroke', 'rod_length', 'compression_height', 'chamber_volume'] },
        { title: 'Arbres à cames', keys: ['duration_at_50_thou', 'lift', 'intake_lobe_center', 'exhaust_lobe_center', 'lobe_separation', 'advance'] },
        { title: 'Admission', keys: ['plenum_volume', 'plenum_cross_section_area', 'runner_length', 'intake_flow_rate', 'runner_flow_rate', 'intake_runner_volume'] },
        { title: 'Échappement', keys: ['primary_length', 'primary_tube_length', 'length', 'outlet_flow_rate', 'primary_flow_rate', 'exhaust_runner_volume', 'audio_volume'] },
        { title: 'Régime et démarrage', keys: ['redline', 'starter_torque', 'starter_speed', 'simulation_frequency', 'throttle_gamma'] }
    ];
    const ECU_KEYS = ['rev_limit', 'limiter_duration', 'idle_throttle_plate_position', 'max_burning_efficiency'];

    function groups(doc, spec) {
        return spec.map(g => ({ title: g.title, fields: g.keys.flatMap(k => all(doc, k)) })).filter(g => g.fields.length);
    }

    const api = { parse, apply, simple, timing, withTiming, displacementL, compressionRatio, groups, MEDIUM, ECU_KEYS, UNIT_SI, fmt, si };
    if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.EngineDesigner = api;
})(typeof window !== 'undefined' ? window : globalThis);
