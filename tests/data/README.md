# Test data

`js_*.pat` are reference pattern files written by the JavaScript encoder
`js/pat-encoder.js` of webDisplayTools (a copy is expected in
`reference/js/`, or give its path as a second argument). Each frame stores a
brightness range (0-6) as the last byte of every panel block. `tests/test_pattern.py` checks that the Python
encoder produces byte-identical files from the same pixel values.

Regenerate (needs Node.js) from the repository root:

```bash
node tests/data/make_js_reference.js "$PWD" [path/to/pat-encoder.js]
```
