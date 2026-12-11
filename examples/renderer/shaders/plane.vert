#version 330
out vec2 at; // where in the plane: the disc's edge is 1 from its middle
uniform mat4 to_clip;
uniform int shape; // 0 the disc's square, 1 its rim and 2 its normal, the last two as lines
void main() {
    vec3 place = vec3(0.0, 0.0, float(gl_VertexID) * 0.4);
    if (shape == 0)
        place = vec3(vec2(float(gl_VertexID & 1), float(gl_VertexID >> 1)) * 2.0 - 1.0, 0.0);
    else if (shape == 1)
        place = vec3(cos(float(gl_VertexID) * 6.2831853 / 96.0), sin(float(gl_VertexID) * 6.2831853 / 96.0), 0.0);
    at = place.xy;
    gl_Position = to_clip * vec4(place, 1.0);
}
