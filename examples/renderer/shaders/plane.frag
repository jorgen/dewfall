#version 330
in vec2 at;
out vec4 color;
uniform int shape;
uniform float strength;

// How much of a line `width` pixels wide covers this fragment, `distance` from its middle.
float stroke(float distance, float per_pixel, float width) {
    return 1.0 - clamp(distance / max(per_pixel, 1e-6) - width * 0.5 + 0.5, 0.0, 1.0);
}

void main() {
    if (shape != 0) {
        color = vec4(1.0, 0.72, 0.25, 0.9 * strength);
        return;
    }
    float from_middle = length(at);
    if (from_middle > 1.0)
        discard;
    vec2 cell = at * 8.0;
    vec2 to_line = abs(fract(cell - 0.5) - 0.5);
    vec2 per_pixel = fwidth(cell);
    float grid = max(stroke(to_line.x, per_pixel.x, 1.0), stroke(to_line.y, per_pixel.y, 1.0));
    float axes = max(stroke(abs(cell.x), per_pixel.x, 2.0), stroke(abs(cell.y), per_pixel.y, 2.0));
    float rim = stroke(1.0 - from_middle, fwidth(from_middle), 4.0);
    color = vec4(1.0, 0.72, 0.25, max(max(0.16, grid * 0.35), max(axes * 0.6, rim * 0.85)) * strength);
}
