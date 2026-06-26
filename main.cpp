#include <GL/glut.h>
#include <cmath>
#include <iostream>
#include <vector>
#include <ctime>
#include <cstdlib>
#include <cstdio>
#include "Boid.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Variables de cámara
float camAngleX = 20.0f;
float camAngleY = 45.0f;
float camDist   = 50.0f;
int   lastMX = 0, lastMY = 0;
bool  dragging = false;

// Parámetros del Flocking
float sepWeight = 1.5f;
float aliWeight = 1.0f;
float cohWeight = 1.0f;
float boundary = 25.0f; // Espacio donde se mueven

// Parámetros adicionales
float neighborDist = 6.0f;
float separationDist = 2.5f;
int numBoids = 100;
int borderMode = 0; // 0: Toroidal, 1: Rebote

std::vector<Boid> flock;

// Variables para el delta time
int oldTimeSinceStart = 0;

void initBoids(int count) {
    flock.clear();
    std::srand(static_cast<unsigned int>(std::time(nullptr)));
    for (int i = 0; i < count; i++) {
        float x = (std::rand() % 100) / 100.0f * (boundary * 2) - boundary;
        float y = (std::rand() % 100) / 100.0f * (boundary * 2) - boundary;
        float z = (std::rand() % 100) / 100.0f * (boundary * 2) - boundary;
        flock.emplace_back(x, y, z);
    }
}

void drawBoid(const Boid& b) {
    glPushMatrix();
    glTranslatef(b.position.x, b.position.y, b.position.z);
    
    // Calcular yaw y pitch a partir de la velocidad
    float yaw = std::atan2(b.velocity.x, b.velocity.z) * (180.0f / M_PI);
    float pitch = std::atan2(-b.velocity.y, std::sqrt(b.velocity.x*b.velocity.x + b.velocity.z*b.velocity.z)) * (180.0f / M_PI);
    
    // Rotar según orientación. El cono por defecto apunta en Z+.
    glRotatef(yaw, 0.0f, 1.0f, 0.0f);
    glRotatef(pitch, 1.0f, 0.0f, 0.0f);
    
    // Color según posición o fijo
    GLfloat colorAmbient[] = {0.2f, 0.2f, 0.8f, 1.0f};
    GLfloat colorDiffuse[] = {0.3f, 0.6f, 1.0f, 1.0f};
    glMaterialfv(GL_FRONT, GL_AMBIENT, colorAmbient);
    glMaterialfv(GL_FRONT, GL_DIFFUSE, colorDiffuse);
    
    glutSolidCone(0.3, 1.2, 8, 4); // Radio 0.3, largo 1.2
    
    glPopMatrix();
}

void drawBounds() {
    glDisable(GL_LIGHTING);
    glColor3f(0.0f, 1.0f, 0.0f); // Contorno verde
    glutWireCube(boundary * 2.0f);
    glEnable(GL_LIGHTING);
}

void renderTextOSD() {
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    int w = glutGet(GLUT_WINDOW_WIDTH);
    int h = glutGet(GLUT_WINDOW_HEIGHT);
    gluOrtho2D(0, w, 0, h);
    
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glColor3f(1.0f, 1.0f, 1.0f); // Texto blanco
    
    char buffer[256];
    std::sprintf(buffer, "Boids: %d (+/-)  |  Border: %s (B)", numBoids, borderMode == 0 ? "Toroidal" : "Rebote");
    glRasterPos2i(10, h - 20);
    for (char* c = buffer; *c != '\0'; c++) {
        glutBitmapCharacter(GLUT_BITMAP_HELVETICA_18, *c);
    }
    
    std::sprintf(buffer, "Sep(1/2): %.1f | Ali(3/4): %.1f | Coh(5/6): %.1f", sepWeight, aliWeight, cohWeight);
    glRasterPos2i(10, h - 45);
    for (char* c = buffer; *c != '\0'; c++) {
        glutBitmapCharacter(GLUT_BITMAP_HELVETICA_18, *c);
    }
    
    std::sprintf(buffer, "Vecindad(7/8): %.1f | Dist.Sep(9/0): %.1f", neighborDist, separationDist);
    glRasterPos2i(10, h - 70);
    for (char* c = buffer; *c != '\0'; c++) {
        glutBitmapCharacter(GLUT_BITMAP_HELVETICA_18, *c);
    }
    
    glEnable(GL_LIGHTING);
    glEnable(GL_DEPTH_TEST);
    
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
}

void display() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(60.0, 16.0/9.0, 0.1, 200.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    float ex = camDist * std::sin(camAngleY * M_PI/180.f) * std::cos(camAngleX * M_PI/180.f);
    float ey = camDist * std::sin(camAngleX * M_PI/180.f);
    float ez = camDist * std::cos(camAngleY * M_PI/180.f) * std::cos(camAngleX * M_PI/180.f);
    gluLookAt(ex, ey, ez, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0);

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    GLfloat lightPos[] = { 0.0f, boundary*1.5f, 0.0f, 1.0f };
    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);

    drawBounds();

    for (const auto& b : flock) {
        drawBoid(b);
    }

    renderTextOSD();

    glutSwapBuffers();
}

void update() {
    int timeSinceStart = glutGet(GLUT_ELAPSED_TIME);
    int deltaTime = timeSinceStart - oldTimeSinceStart;
    oldTimeSinceStart = timeSinceStart;
    
    // Limitar el dt por si hay lagazos
    float dt = deltaTime / 1000.0f;
    if (dt > 0.05f) dt = 0.05f;

    // Actualizar Boids
    // Utilizamos copias o el estado actual para que todos se actualicen al mismo tiempo basándose en el frame anterior
    std::vector<Boid> boidsSnapshot = flock;
    
    for (auto& b : flock) {
        b.flock(boidsSnapshot, sepWeight, aliWeight, cohWeight, neighborDist, separationDist, boundary, borderMode);
        // Ajustamos la velocidad temporal multiplicándola artificialmente para que el dt constante visualice buen movimiento
        b.update(dt * 10.0f); // multiplicador para dar vida
        b.borders(boundary, boundary, boundary, borderMode);
    }
    
    glutPostRedisplay();
}

void reshape(int w, int h) {
    if (h == 0) h = 1;
    glViewport(0, 0, w, h);
}

void mouseBtn(int btn, int state, int x, int y) {
    if (btn == GLUT_LEFT_BUTTON) {
        dragging = (state == GLUT_DOWN);
        lastMX = x; lastMY = y;
    }
    // Rueda del ratón en algunos SO
    if (btn == 3) { camDist -= 2.0f; if (camDist < 5.0f) camDist = 5.0f; }
    if (btn == 4) { camDist += 2.0f; }
}

void mouseMotion(int x, int y) {
    if (dragging) {
        camAngleY += (x - lastMX) * 0.5f;
        camAngleX += (y - lastMY) * 0.5f;
        if (camAngleX > 89.0f) camAngleX = 89.0f;
        if (camAngleX < -89.0f) camAngleX = -89.0f;
        lastMX = x; lastMY = y;
    }
}

void keyboard(unsigned char key, int x, int y) {
    if (key == 27) exit(0); // ESC
    if (key == '1') { sepWeight += 0.1f; }
    if (key == '2') { sepWeight -= 0.1f; if(sepWeight<0)sepWeight=0; }
    if (key == '3') { aliWeight += 0.1f; }
    if (key == '4') { aliWeight -= 0.1f; if(aliWeight<0)aliWeight=0; }
    if (key == '5') { cohWeight += 0.1f; }
    if (key == '6') { cohWeight -= 0.1f; if(cohWeight<0)cohWeight=0; }
    if (key == '7') { neighborDist += 0.5f; }
    if (key == '8') { neighborDist -= 0.5f; if(neighborDist<0)neighborDist=0; }
    if (key == '9') { separationDist += 0.5f; }
    if (key == '0') { separationDist -= 0.5f; if(separationDist<0)separationDist=0; }
    if (key == 'b' || key == 'B') { borderMode = (borderMode + 1) % 2; }
    if (key == '+') { 
        numBoids += 10; 
        for (int i=0; i<10; i++) {
            float bx = (std::rand() % 100) / 100.0f * (boundary * 2) - boundary;
            float by = (std::rand() % 100) / 100.0f * (boundary * 2) - boundary;
            float bz = (std::rand() % 100) / 100.0f * (boundary * 2) - boundary;
            flock.emplace_back(bx, by, bz);
        }
    }
    if (key == '-') { 
        numBoids -= 10; 
        if (numBoids < 1) numBoids = 1; 
        while (flock.size() > (size_t)numBoids) {
            flock.pop_back();
        }
    }
}

int main(int argc, char** argv) {
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(1280, 720);
    glutCreateWindow("Lab 10: Flocking Boids 3D");

    glClearColor(0.05f, 0.05f, 0.1f, 1.0f); // Fondo oscuro
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_COLOR_MATERIAL);

    initBoids(numBoids); // Instanciar boids

    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutIdleFunc(update);
    glutMouseFunc(mouseBtn);
    glutMotionFunc(mouseMotion);
    glutKeyboardFunc(keyboard);

    std::cout << "=== Laboratorio 10: Boids 3D ===\n"
              << "- Clic izquierdo: Orbitar Camara\n"
              << "- Rueda: Zoom\n"
              << "== Controles (Teclado) ==\n"
              << " 1/2 : Aumentar/Disminuir Separación\n"
              << " 3/4 : Aumentar/Disminuir Alineación\n"
              << " 5/6 : Aumentar/Disminuir Cohesión\n"
              << " 7/8 : Aumentar/Disminuir Distancia Vecindad\n"
              << " 9/0 : Aumentar/Disminuir Distancia de Separación\n"
              << " +/- : Añadir o Quitar Boids (de 10 en 10)\n"
              << "  B  : Cambiar modo de Borde (Toroidal / Rebote)\n"
              << "- ESC: Salir\n";

    oldTimeSinceStart = glutGet(GLUT_ELAPSED_TIME);
    glutMainLoop();
    return 0;
}
