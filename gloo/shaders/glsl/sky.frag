#version 330 core

in float screen_y;
out vec4 frag_color;

void main() {
    vec3 horizon = vec3(0.80, 0.86, 0.92);
    vec3 zenith = vec3(0.42, 0.60, 0.84);
    frag_color = vec4(mix(horizon, zenith, smoothstep(0.2, 1.0, screen_y)), 1.0);
}
