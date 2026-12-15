// node tools/engine_designer/cli.js <template.mr> <out.mr> '{"displacementL":3.5,"redlineRpm":7200,"ecuStyle":"sport"}'
const fs = require('fs');
const D = require('./core.js');
const [, , tpl, out, json] = process.argv;
if (!tpl || !out) { console.error('usage: cli.js template.mr out.mr [simple-params-json]'); process.exit(2); }
const doc = D.parse(fs.readFileSync(tpl, 'utf8'));
fs.writeFileSync(out, D.simple(doc, JSON.parse(json || '{}')));
