/*
 * ESP32-CAM - Sistema de Captura e Transmissão em Tempo Real
 * 
 * Implementação com:
 * - Rate Monotonic Scheduling (RMS) com função de escalonamento explícita
 * - Semáforos para sincronização
 * - FreeRTOS para gerenciamento de tarefas
 * - Análise de escalonabilidade em tempo real
 * - Captura de imagens com câmera OV2640
 * - Transmissão via WiFi
 * 
 * Hardware: ESP32-CAM (AI-Thinker)
 * IDE: Arduino IDE
 */

#include "esp_camera.h"
#include "WiFi.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <Arduino.h>
#include <math.h>

// ========================================
// Cnonfiguração do Wi-Fi
// ========================================
const char* ssid = "cafe";
const char* password = "xyz";
const char* serverIP = "192.168.1.100";
const int serverPort = 8080;

// ========================================
// Configurações da ESP32-CAM (AI-Thinker)
// ========================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ========================================
// Estrutura das tarefas do RMS
// ========================================
typedef struct {
    const char* name;              
    TaskFunction_t function;       
    uint32_t period_ms;            
    uint32_t wcet_ms;              
    uint32_t deadline_ms;          
    UBaseType_t priority;          
    TaskHandle_t handle;           
    uint32_t last_execution;       
    uint32_t execution_count;      
    uint32_t missed_deadlines;     
    uint32_t max_exec_time;        
    bool schedulable;              
} RMS_Task;

// ========================================
// Definição das tarefas RMS
// ========================================
#define NUM_TASKS 4

// declarando as tarefas
void taskCaptureImage(void* parameter);
void taskProcessImage(void* parameter);
void taskTransmitImage(void* parameter);
void taskMonitor(void* parameter);

// Tabela de tarefas RMS (ordenadas por período crescente)
RMS_Task rms_tasks[NUM_TASKS] = {
    // Task 1: Captura (período mais curto = prioridade mais alta)
    {
        .name = "Capture",
        .function = taskCaptureImage,
        .period_ms = 150,
        .wcet_ms = 40,              // wcet tera estimativa conservadora
        .deadline_ms = 150,
        .priority = 0,              // será calculado
        .handle = NULL,
        .last_execution = 0,
        .execution_count = 0,
        .missed_deadlines = 0,
        .max_exec_time = 0,
        .schedulable = false
    },
    // Task 2: Processamento
    {
        .name = "Process",
        .function = taskProcessImage,
        .period_ms = 300,
        .wcet_ms = 80,
        .deadline_ms = 300,
        .priority = 0,
        .handle = NULL,
        .last_execution = 0,
        .execution_count = 0,
        .missed_deadlines = 0,
        .max_exec_time = 0,
        .schedulable = false
    },
    // Task 3: Transmissão
    {
        .name = "Transmit",
        .function = taskTransmitImage,
        .period_ms = 450,
        .wcet_ms = 120,
        .deadline_ms = 450,
        .priority = 0,
        .handle = NULL,
        .last_execution = 0,
        .execution_count = 0,
        .missed_deadlines = 0,
        .max_exec_time = 0,
        .schedulable = false
    },
    // Task 4: Monitor
    {
        .name = "Monitor",
        .function = taskMonitor,
        .period_ms = 1000,
        .wcet_ms = 50,
        .deadline_ms = 1000,
        .priority = 0,
        .handle = NULL,
        .last_execution = 0,
        .execution_count = 0,
        .missed_deadlines = 0,
        .max_exec_time = 0,
        .schedulable = false
    }
};

// ========================================
// Estrutura de dados
// ========================================
typedef struct {
    uint8_t* data;
    size_t length;
    uint32_t timestamp;
    bool valid;
} ImageBuffer;

#define NUM_BUFFERS 3
ImageBuffer imageBuffers[NUM_BUFFERS];
volatile int captureBufferIdx = 0;
volatile int processBufferIdx = 1;
volatile int transmitBufferIdx = 2;

// ========================================
// Semáforos e Sincronização
// ========================================
SemaphoreHandle_t xSemaphoreImageReady;
SemaphoreHandle_t xSemaphoreProcessed;
SemaphoreHandle_t xSemaphoreTransmitted;
SemaphoreHandle_t xMutexBufferAccess;
SemaphoreHandle_t xMutexRMSAccess;  // Protege acesso à estrutura do RMS

// ========================================
// Variáveis globais de escalonamento
// ========================================
volatile uint32_t totalDroppedFrames = 0;
volatile bool systemSchedulable = false;
WiFiClient client;

// ========================================
// Função de análise de escalonamento RMS
// ========================================
bool analyzeRMSSchedulability() {
    Serial.println("\n========================================");
    Serial.println("  Análise de escalonabilidade RMS        ");
    Serial.println("========================================");
    
    // 1. Calcular utilização total do sistema
    float totalUtilization = 0.0;
    
    for (int i = 0; i < NUM_TASKS; i++) {
        float ui = (float)rms_tasks[i].wcet_ms / (float)rms_tasks[i].period_ms;
        totalUtilization += ui;
        
        Serial.printf("Task %s: U_%d = %d/%d = %.4f\n", 
                     rms_tasks[i].name, i, 
                     rms_tasks[i].wcet_ms, 
                     rms_tasks[i].period_ms, 
                     ui);
    }
    
    Serial.printf("\nUtilização Total: U = %.4f\n", totalUtilization);
    
    // 2. Testar Liu & Layland
    // Para n tarefas: U ≤ n(2^(1/n) - 1)
    float liu_layland_bound = NUM_TASKS * (pow(2.0, 1.0/NUM_TASKS) - 1.0);
    
    Serial.printf("Limite de Liu & Layland: %.4f\n", liu_layland_bound);
    
    bool liu_test = (totalUtilization <= liu_layland_bound);
    Serial.printf("Teste de Liu & Layland: %s\n", 
                 liu_test ? "✓ PASSOU" : "✗ FALHOU");
    
    // 3. Teste de utilização simples
    bool util_test = (totalUtilization <= 1.0);
    Serial.printf("Teste de Utilização: %s (U %s 1.0)\n", 
                 util_test ? "✓ PASSOU" : "✗ FALHOU",
                 util_test ? "≤" : ">");
    
    // 4. Teste de análise de tempo de resposta (exato)
    bool response_time_test = true;
    
    Serial.println("\n--- Análise de Tempo de Resposta ---");
    
    for (int i = 0; i < NUM_TASKS; i++) {
        uint32_t Ri = rms_tasks[i].wcet_ms;  // Inicialização
        uint32_t Ri_prev;
        int iterations = 0;
        const int MAX_ITERATIONS = 100;
        
        do {
            Ri_prev = Ri;
            Ri = rms_tasks[i].wcet_ms;
            
            // Somar interferência de tarefas de maior prioridade
            for (int j = 0; j < i; j++) {
                Ri += (uint32_t)ceil((float)Ri_prev / rms_tasks[j].period_ms) * rms_tasks[j].wcet_ms;
            }
            
            iterations++;
            
            if (iterations >= MAX_ITERATIONS) {
                Serial.printf("Task %s: Não convergiu (timeout)\n", rms_tasks[i].name);
                response_time_test = false;
                break;
            }
            
        } while (Ri != Ri_prev);
        
        rms_tasks[i].schedulable = (Ri <= rms_tasks[i].deadline_ms);
        
        Serial.printf("Task %s: R_%d = %d ms, D_%d = %d ms → %s\n",
                     rms_tasks[i].name, i, Ri, i, rms_tasks[i].deadline_ms,
                     rms_tasks[i].schedulable ? "OK" : "Falha");
        
        if (!rms_tasks[i].schedulable) {
            response_time_test = false;
        }
    }
    
    // 5. Resultado final
    Serial.println("\n========================================");
    bool schedulable = liu_test || (util_test && response_time_test);
    
    if (schedulable) {
        Serial.println("Sistema Escalonável pelo RMS");
        Serial.println("Todas as tarefas cumprirão deadlines");
    } else {
        Serial.println("Sistema não escalonável");
        Serial.println("Algumas tarefas podem perder deadlines");
    }
    Serial.println("========================================\n");
    
    return schedulable;
}

// ========================================
// Função de atribuição de prioridades RMS
// ========================================
void assignRMSPriorities() {
    Serial.println("\n========================================");
    Serial.println("  Atribuição de prioridade RMS          ");
    Serial.println("========================================");
    Serial.println("Regra: Período menor → Prioridade maior\n");
    
    // Já foi ordenado por período crescente na definição
    // Atribuir prioridades inversamente ao índice
    UBaseType_t base_priority = configMAX_PRIORITIES - 2;                                 
    
    for (int i = 0; i < NUM_TASKS; i++) {
        // Período menor (índice menor) = prioridade maior
        rms_tasks[i].priority = base_priority - i;
        
        Serial.printf("Task %s: Período=%dms → Prioridade=%d\n",
                     rms_tasks[i].name,
                     rms_tasks[i].period_ms,
                     rms_tasks[i].priority);
    }
    
    Serial.println("========================================\n");
}

// ========================================
// Função auxiliar: Registrar execução
// ========================================
void registerExecution(int task_idx, uint32_t exec_time) {
    if (xSemaphoreTake(xMutexRMSAccess, pdMS_TO_TICKS(10)) == pdTRUE) {
        
        rms_tasks[task_idx].execution_count++;
        rms_tasks[task_idx].last_execution = millis();
        
        if (exec_time > rms_tasks[task_idx].max_exec_time) {
            rms_tasks[task_idx].max_exec_time = exec_time;
        }
        
        // Verificar o(s) deadline
        if (exec_time > rms_tasks[task_idx].deadline_ms) {
            rms_tasks[task_idx].missed_deadlines++;
            Serial.printf("[RMS] DEADLINE MISS: %s - %dms (limite: %dms)\n",
                         rms_tasks[task_idx].name,
                         exec_time,
                         rms_tasks[task_idx].deadline_ms);
        }
        
        xSemaphoreGive(xMutexRMSAccess);
    }
}

// ========================================
// Iniciar a câmera
// ========================================
bool initCamera() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sscb_sda = SIOD_GPIO_NUM;
    config.pin_sscb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    
    if(psramFound()) {
        config.frame_size = FRAMESIZE_SVGA;
        config.jpeg_quality = 10;
        config.fb_count = 2;
    } else {
        config.frame_size = FRAMESIZE_VGA;
        config.jpeg_quality = 12;
        config.fb_count = 1;
    }
    
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("Erro ao inicializar câmera: 0x%x\n", err);
        return false;
    }
    
    sensor_t * s = esp_camera_sensor_get();
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
    s->set_saturation(s, 0);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_hmirror(s, 0);
    s->set_vflip(s, 0);
    
    return true;
}

// ========================================
// TASK 1: Captura da imagem
// ========================================
void taskCaptureImage(void* parameter) {
    int task_idx = 0;  // Índice na tabela RMS
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(rms_tasks[task_idx].period_ms);
    
    Serial.printf("[%s] Task iniciada (Prioridade: %d)\n", 
                 rms_tasks[task_idx].name, 
                 rms_tasks[task_idx].priority);
    
    while(1) {
        uint32_t startTime = millis();
        
        camera_fb_t* fb = esp_camera_fb_get();
        
        if (fb) {
            if (xSemaphoreTake(xMutexBufferAccess, pdMS_TO_TICKS(10)) == pdTRUE) {
                
                if (!imageBuffers[captureBufferIdx].valid) {
                    if (imageBuffers[captureBufferIdx].data == NULL || 
                        imageBuffers[captureBufferIdx].length < fb->len) {
                        
                        if (imageBuffers[captureBufferIdx].data != NULL) {
                            free(imageBuffers[captureBufferIdx].data);
                        }
                        imageBuffers[captureBufferIdx].data = (uint8_t*)malloc(fb->len);
                    }
                    
                    if (imageBuffers[captureBufferIdx].data != NULL) {
                        memcpy(imageBuffers[captureBufferIdx].data, fb->buf, fb->len);
                        imageBuffers[captureBufferIdx].length = fb->len;
                        imageBuffers[captureBufferIdx].timestamp = millis();
                        imageBuffers[captureBufferIdx].valid = true;
                        
                        xSemaphoreGive(xSemaphoreImageReady);
                        
                        Serial.printf("[%s] Frame capturado: %d bytes\n", 
                                     rms_tasks[task_idx].name, fb->len);
                    } else {
                        totalDroppedFrames++;
                    }
                } else {
                    totalDroppedFrames++;
                    Serial.printf("[%s] Buffer ocupado - frame descartado\n", 
                                 rms_tasks[task_idx].name);
                }
                
                xSemaphoreGive(xMutexBufferAccess);
            }
            
            esp_camera_fb_return(fb);
        }
        
        uint32_t execTime = millis() - startTime;
        registerExecution(task_idx, execTime);
        
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// ========================================
// TASK 2: Processamento
// ========================================
void taskProcessImage(void* parameter) {
    int task_idx = 1;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(rms_tasks[task_idx].period_ms);
    
    Serial.printf("[%s] Task iniciada (Prioridade: %d)\n", 
                 rms_tasks[task_idx].name, 
                 rms_tasks[task_idx].priority);
    
    while(1) {
        if (xSemaphoreTake(xSemaphoreImageReady, pdMS_TO_TICKS(rms_tasks[task_idx].period_ms)) == pdTRUE) {
            
            uint32_t startTime = millis();
            
            if (xSemaphoreTake(xMutexBufferAccess, pdMS_TO_TICKS(50)) == pdTRUE) {
                
                if (imageBuffers[captureBufferIdx].valid) {
                    int temp = captureBufferIdx;
                    captureBufferIdx = processBufferIdx;
                    processBufferIdx = temp;
                    
                    xSemaphoreGive(xMutexBufferAccess);
                    
                    // Processamento simulado
                    uint32_t checksum = 0;
                    for (size_t i = 0; i < imageBuffers[processBufferIdx].length; i += 100) {
                        checksum += imageBuffers[processBufferIdx].data[i];
                    }
                    
                    Serial.printf("[%s] Frame processado - Checksum: 0x%08X\n", 
                                 rms_tasks[task_idx].name, checksum);
                    
                    xSemaphoreGive(xSemaphoreProcessed);
                    
                } else {
                    xSemaphoreGive(xMutexBufferAccess);
                }
            }
            
            uint32_t execTime = millis() - startTime;
            registerExecution(task_idx, execTime);
        }
        
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// ========================================
// TASK 3: Transmissão
// ========================================
void taskTransmitImage(void* parameter) {
    int task_idx = 2;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(rms_tasks[task_idx].period_ms);
    
    Serial.printf("[%s] Task iniciada (Prioridade: %d)\n", 
                 rms_tasks[task_idx].name, 
                 rms_tasks[task_idx].priority);
    
    while(1) {
        if (xSemaphoreTake(xSemaphoreProcessed, pdMS_TO_TICKS(rms_tasks[task_idx].period_ms)) == pdTRUE) {
            
            uint32_t startTime = millis();
            
            if (xSemaphoreTake(xMutexBufferAccess, pdMS_TO_TICKS(50)) == pdTRUE) {
                
                if (imageBuffers[processBufferIdx].valid) {
                    int temp = processBufferIdx;
                    processBufferIdx = transmitBufferIdx;
                    transmitBufferIdx = temp;
                    
                    xSemaphoreGive(xMutexBufferAccess);
                    
                    if (WiFi.status() == WL_CONNECTED) {
                        if (client.connect(serverIP, serverPort)) {
                            
                            client.println("POST /upload HTTP/1.1");
                            client.printf("Host: %s\n", serverIP);
                            client.println("Content-Type: image/jpeg");
                            client.printf("Content-Length: %d\n", imageBuffers[transmitBufferIdx].length);
                            client.println("Connection: close");
                            client.println();
                            
                            size_t sent = client.write(imageBuffers[transmitBufferIdx].data, 
                                                       imageBuffers[transmitBufferIdx].length);
                            
                            client.stop();
                            
                            Serial.printf("[%s] Frame transmitido: %d bytes\n", 
                                         rms_tasks[task_idx].name, sent);
                        }
                    }
                    
                    if (xSemaphoreTake(xMutexBufferAccess, pdMS_TO_TICKS(50)) == pdTRUE) {
                        imageBuffers[transmitBufferIdx].valid = false;
                        xSemaphoreGive(xMutexBufferAccess);
                    }
                    
                    xSemaphoreGive(xSemaphoreTransmitted);
                    
                } else {
                    xSemaphoreGive(xMutexBufferAccess);
                }
            }
            
            uint32_t execTime = millis() - startTime;
            registerExecution(task_idx, execTime);
        }
        
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// ========================================
// TASK 4: Monitoramento
// ========================================
void taskMonitor(void* parameter) {
    int task_idx = 3;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(rms_tasks[task_idx].period_ms);
    
    Serial.printf("[%s] Task iniciada (Prioridade: %d)\n", 
                 rms_tasks[task_idx].name, 
                 rms_tasks[task_idx].priority);
    
    while(1) {
        uint32_t startTime = millis();
        
        Serial.println("\n╔════════════════════════════════════════╗");
        Serial.println("║   Estatísticas do Sistema  RMS         ║");
        Serial.println("╠════════════════════════════════════════╣");
        
        if (xSemaphoreTake(xMutexRMSAccess, pdMS_TO_TICKS(100)) == pdTRUE) {
            
            for (int i = 0; i < NUM_TASKS; i++) {
                Serial.printf("║ Task: %-10s                    ║\n", rms_tasks[i].name);
                Serial.printf("║   Período: %4d ms  Prioridade: %2d   ║\n", 
                             rms_tasks[i].period_ms, rms_tasks[i].priority);
                Serial.printf("║   Execuções: %6d                  ║\n", 
                             rms_tasks[i].execution_count);
                Serial.printf("║   Tempo Máx: %4d ms (WCET: %4d)  ║\n", 
                             rms_tasks[i].max_exec_time, rms_tasks[i].wcet_ms);
                Serial.printf("║   Deadlines Perdidos: %4d         ║\n", 
                             rms_tasks[i].missed_deadlines);
                Serial.printf("║   Utilização: %.2f%%                ║\n", 
                             100.0 * rms_tasks[i].max_exec_time / rms_tasks[i].period_ms);
                Serial.println("╠════════════════════════════════════════╣");
            }
            
            xSemaphoreGive(xMutexRMSAccess);
        }
        
        Serial.printf("║ Frames Perdidos: %6d             ║\n", totalDroppedFrames);
        Serial.printf("║ Sistema Escalonável: %s            ║\n", 
                     systemSchedulable ? "✓ SIM" : "✗ NÃO");
        Serial.printf("║ Heap Livre: %8d bytes        ║\n", ESP.getFreeHeap());
        Serial.printf("║ WiFi: %-10s RSSI: %4d dBm  ║\n", 
                     WiFi.status() == WL_CONNECTED ? "CONECTADO" : "OFFLINE",
                     WiFi.RSSI());
        Serial.println("╚════════════════════════════════════════╝\n");
        
        uint32_t execTime = millis() - startTime;
        registerExecution(task_idx, execTime);
        
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// ========================================
// Configuração
// ========================================
void setup() {
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("\n\n");
    Serial.println("╔════════════════════════════════════════╗");
    Serial.println("║   BusVision - Sistema RTOS com RMS     ║");
    Serial.println("║  Rate Monotonic Scheduling Analysis    ║");
    Serial.println("╚════════════════════════════════════════╝\n");
    
    // Inicializar buffers
    for (int i = 0; i < NUM_BUFFERS; i++) {
        imageBuffers[i].data = NULL;
        imageBuffers[i].length = 0;
        imageBuffers[i].timestamp = 0;
        imageBuffers[i].valid = false;
    }
    
    // Criando os semáforos
    xSemaphoreImageReady = xSemaphoreCreateBinary();
    xSemaphoreProcessed = xSemaphoreCreateBinary();
    xSemaphoreTransmitted = xSemaphoreCreateBinary();
    xMutexBufferAccess = xSemaphoreCreateMutex();
    xMutexRMSAccess = xSemaphoreCreateMutex();
    
    if (!xSemaphoreImageReady || !xSemaphoreProcessed || 
        !xSemaphoreTransmitted || !xMutexBufferAccess || !xMutexRMSAccess) {
        Serial.println("ERRO FATAL: Falha ao criar semáforos!");
        while(1) delay(1000);
    }
    
    // Atribuir prioridades RMS
    assignRMSPriorities();
    
    // Analisar escalonabilidade
    systemSchedulable = analyzeRMSSchedulability();
    
    if (!systemSchedulable) {
        Serial.println("AVISO: Sistema pode não cumprir todos os deadlines!");
        Serial.println("Considere ajustar períodos ou otimizar código.\n");
    }
    
    // Inicializar câmera
    Serial.println("Inicializando câmera...");
    if (!initCamera()) {
        Serial.println("ERRO FATAL: Falha ao inicializar a câmera!");
        while(1) delay(1000);
    }
    Serial.println("Câmera inicializada\n");
    
    // Conectar WiFi
    Serial.printf("Conectando WiFi: %s ", ssid);
    WiFi.begin(ssid, password);
    WiFi.setSleep(false);
    
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
        delay(500);
        Serial.print(".");
        attempts++;
    }
    
    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("Conectado");
        Serial.printf("IP: %s\n\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("Falhou\n");
    }
    
    // Criar tasks com prioridades RMS
    Serial.println("Criando tasks FreeRTOS com escalonamento RMS...\n");
    
    for (int i = 0; i < NUM_TASKS; i++) {
        BaseType_t result = xTaskCreatePinnedToCore(
            rms_tasks[i].function,
            rms_tasks[i].name,
            (i == 2) ? 8192 : 4096,  // Stack maior para transmissão
            (void*)i,                 // Passar índice como parâmetro
            rms_tasks[i].priority,
            &rms_tasks[i].handle,
            (i < 3) ? 1 : 0          // Core 1 para tarefas críticas, Core 0 para monitor
        );
        
        if (result == pdPASS) {
            Serial.printf("✓ Task '%s' criada - Prioridade: %d, Core: %d\n",
                         rms_tasks[i].name,
                         rms_tasks[i].priority,
                         (i < 3) ? 1 : 0);
        } else {
            Serial.printf("Falha ao criar task '%s'\n", rms_tasks[i].name);
        }
    }
    
    Serial.println("\nSistema inicializado!");
    Serial.println("Escalonamento RMS ativo");
    Serial.println("Monitoramento de deadlines ativo\n");
    Serial.println("Iniciando captura em tempo real...\n");
}

// ========================================
// LOOP (não utilizado - sistema totalmente em RTOS)
// ========================================
void loop() {
    vTaskDelay(portMAX_DELAY);
}
