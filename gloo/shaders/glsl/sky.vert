#version 330 core

in vec3 vertex_ndc_position;
out float screen_y;

void main() {
    // z = w = 1 puts the quad exactly on the far plane, so with GL_LEQUAL it
    // only covers pixels where nothing else was drawn.
    gl_Position = vec4(vertex_ndc_position.xy, 1.0, 1.0);
    screen_y = vertex_ndc_position.y * 0.5 + 0.5;
}
