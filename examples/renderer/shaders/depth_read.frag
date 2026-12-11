#version 330
out vec4 bytes;
uniform highp sampler2D depths;
uniform ivec2 corner;
void main() {
    uint bits = floatBitsToUint(texelFetch(depths, corner + ivec2(gl_FragCoord.xy), 0).r);
    bytes = vec4(uvec4(bits, bits >> 8, bits >> 16, bits >> 24) & 0xffu) / 255.0;
}
