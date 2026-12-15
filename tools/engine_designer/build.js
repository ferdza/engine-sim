// node tools/engine_designer/build.js  ->  tools/engine_designer.html (one self-contained file, open it in a browser)
const fs = require('fs');
const path = require('path');
const dir = path.join(__dirname, '../../assets/engines/atg-video-2');
const templates = fs.readdirSync(dir).filter(f => /^\d\d_.*\.mr$/.test(f) && !/radial/.test(f)).map(f => {
    const text = fs.readFileSync(path.join(dir, f), 'utf8');
    const name = (/name:\s*"([^"]+)"/.exec(text) || [])[1] || f;
    return { file: f, label: `${name}  (${f.replace(/\.mr$/, '')})`, text };
});
const html = fs.readFileSync(path.join(__dirname, 'ui.html'), 'utf8')
    .replace('/*CORE*/', () => fs.readFileSync(path.join(__dirname, 'core.js'), 'utf8'))
    .replace('/*TEMPLATES*/', () => JSON.stringify(templates).replace(/</g, '\\u003c'));
fs.writeFileSync(path.join(__dirname, '../engine_designer.html'), html);
console.log(`wrote tools/engine_designer.html (${(html.length / 1024).toFixed(0)} KB, ${templates.length} templates)`);
