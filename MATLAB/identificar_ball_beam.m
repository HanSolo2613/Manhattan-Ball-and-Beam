%% Identificación de la planta Ball and Beam
% Entrada: posición ordenada del motor desde la horizontal [pasos].
% Salida: desplazamiento de la bola desde su posición inicial [cm].
% Ensayos 1 a 4: ajuste. Ensayos 5 y 6: validación independiente.

clear;
clc;
close all;

%% 1. Leer el TXT generado por el Arduino
archivo = 'Mediciones ensayos.txt';
lineas = strtrim(readlines(archivo));

% Filas de medición:
% ensayo, tiempo_ms, pasos_desde_horizontal, sensor_cm, regla_cm
esMedicion = ~cellfun('isempty', regexp(cellstr(lineas), '^\d+,', 'once'));
datos = str2double(split(lineas(esMedicion), ','));

% Eventos del motor:
% # PASO, ensayo, tiempo_ms, posicion_acumulada_en_pasos
esPaso = startsWith(lineas, "# PASO,");
eventos = str2double(split(extractAfter(lineas(esPaso), "# PASO,"), ','));

assert(size(datos, 2) == 5 && size(eventos, 2) == 3, ...
    'Revisá que el TXT conserve las mediciones y las líneas # PASO.');

% Trabajar en segundos y conservar las posiciones válidas del TF-Luna.
datos(:, 2)   = datos(:, 2) / 1000;
eventos(:, 2) = eventos(:, 2) / 1000;
datos = datos(isfinite(datos(:, 5)), :);

%% 2. Reconstruir la entrada real de cada ensayo
% Modelo: aceleración = K * posición del motor en pasos.
%
% Un cambio de entrada du en el instante tj aporta al desplazamiento:
%       K * du * (t - tj)^2 / 2, para t >= tj.
%
% Sumando los aportes de todos los pasos obtenemos:
%       desplazamiento_predicho = K * phi.

nEnsayos = 6;
tiempo = cell(nEnsayos, 1);
desplazamiento = cell(nEnsayos, 1);
phi = cell(nEnsayos, 1);
enMovimiento = cell(nEnsayos, 1);

for i = 1:nEnsayos
    mediciones = datos(datos(:, 1) == i, :);
    pasos = eventos(eventos(:, 1) == i, :);

    assert(~isempty(mediciones) && ~isempty(pasos), ...
        'Faltan mediciones o eventos de pasos en el ensayo %d.', i);

    t = mediciones(:, 2);       % Tiempo de cada lectura [s].
    x = mediciones(:, 5);       % Posición corregida de la bola [cm].
    tPaso = pasos(:, 2);        % Instante de cada pulso STEP [s].
    u = pasos(:, 3);            % Posición acumulada del motor [pasos].

    % Posición inicial: promedio antes del primer paso, con la viga horizontal.
    enReposo = t < tPaso(1);
    assert(any(enReposo), 'Falta el registro inicial del ensayo %d.', i);
    xInicial = mean(x(enReposo));

    % Ejemplo: posiciones [1 2 3] corresponden a cambios [+1 +1 +1].
    du = diff([0; u]);

    % Respuesta teórica para K = 1, suponiendo velocidad inicial cero.
    phi_i = zeros(size(t));
    for j = 1:numel(tPaso)
        tiempoDesdePaso = max(t - tPaso(j), 0);
        phi_i = phi_i + 0.5 * du(j) * tiempoDesdePaso.^2;
    end

    tiempo{i} = t;
    desplazamiento{i} = x - xInicial;
    phi{i} = phi_i;
    enMovimiento{i} = t >= tPaso(1);
end

%% 3. Calcular K por mínimos cuadrados con los ensayos 1 al 4
% MATLAB encuentra el K que minimiza la suma de (delta_x - K*phi)^2.
phiAjuste = vertcat(phi{1:4});
xAjuste = vertcat(desplazamiento{1:4});

K = phiAjuste \ xAjuste;

fprintf('Ganancia identificada K = %.6f cm/(s^2·paso)\n', K);
fprintf('Funcion de transferencia: G(s) = %.6f / s^2\n\n', K);

if exist('tf', 'file') == 2 && license('test', 'Control_Toolbox')
    G = tf(K, [1 0 0])   % Denominador: s^2 + 0*s + 0.
end

%% 4. Comparar la predicción con las mediciones
% El RMSE se calcula desde el primer paso. Así el tramo inicial en reposo
% no reduce artificialmente el error informado para el movimiento.
rmse = zeros(nEnsayos, 1);

figure('Color', 'w', 'Name', 'Identificación del Ball and Beam');
tiledlayout(3, 2);

for i = 1:nEnsayos
    xPredicha = K * phi{i};
    idx = enMovimiento{i};
    error = desplazamiento{i}(idx) - xPredicha(idx);
    rmse(i) = sqrt(mean(error.^2));

    if i <= 4
        uso = 'Ajuste';
    else
        uso = 'Validación';
    end

    fprintf('Ensayo %d | %-10s | RMSE = %.3f cm\n', i, uso, rmse(i));

    nexttile;
    plot(tiempo{i}, desplazamiento{i}, 'b.', 'MarkerSize', 9);
    hold on;
    plot(tiempo{i}, xPredicha, 'r-', 'LineWidth', 1.5);
    grid on;
    xlabel('Tiempo [s]');
    ylabel('Desplazamiento [cm]');
    title(sprintf('%s %d | RMSE %.2f cm', uso, i, rmse(i)));
    legend('TF-Luna corregido', 'Modelo', 'Location', 'best');
end


%% 5. Diseñar el PID para la planta identificada
% Requiere Control System Toolbox.
% K proviene de la sección de identificación: aproximadamente -0.6184.
G = tf(K, [1 0 0]);

% Polos deseados del sistema de lazo cerrado.
polosDeseados = [-0.6, -0.6, -0.6, -6];
a = poly(polosDeseados);  % [1, a3, a2, a1, a0]

% Igualar los coeficientes del polinomio de lazo cerrado.
Tf = 1 / a(2);
Ki = a(5) * Tf / K;
Kp = a(4) * Tf / K - Ki * Tf;
Kd = a(3) * Tf / K - Kp * Tf;

% Construir el PID paralelo con derivada filtrada.
C = pid(Kp, Ki, Kd, Tf);

fprintf('\n--- PID para el balanceo de la bola ---\n');
fprintf('Kp = %.4f pasos/cm\n', Kp);
fprintf('Ki = %.4f pasos/(cm*s)\n', Ki);
fprintf('Kd = %.4f pasos*s/cm\n', Kd);
fprintf('Tf = %.4f s\n', Tf);

%% 6. Comprobar estabilidad y simular un cambio de referencia
% La derivada actúa sobre la posición medida. Así, cambiar la referencia
% no genera un pulso derivativo en la orden enviada al motor.
Cr = pid(Kp, Ki);          % Acción proporcional e integral sobre la referencia.
S = feedback(1, G*C);     % Sensibilidad: 1/(1 + G*C).
Tpos = minreal(G*Cr*S);   % Referencia -> desplazamiento de la bola.
Tmotor = minreal(Cr*S);   % Referencia -> pasos ordenados desde la horizontal.

fprintf('Lazo cerrado estable: %d (1 = sí)\n', isstable(feedback(G*C, 1)));

% Prueba local: mover la referencia de 37.5 cm a 38.5 cm.
xInicial = 37.5;
cambioRef = 1;            % cm
t = (0:0.02:25)';
x = xInicial + cambioRef * step(Tpos, t);
u = cambioRef * step(Tmotor, t);

fprintf('Máxima orden simulada: %.2f pasos\n', max(abs(u)));

figure('Color', 'w', 'Name', 'PID del Ball and Beam');
tiledlayout(2, 1);

nexttile;
plot(t, x, 'b', 'LineWidth', 1.5);
hold on;
yline(xInicial + cambioRef, '--k', 'Referencia');
ylabel('Posición [cm]');
grid on;

nexttile;
plot(t, u, 'r', 'LineWidth', 1.5);
hold on;
yline(6, '--k', '+6 pasos');
yline(-6, '--k', '-6 pasos');
xlabel('Tiempo [s]');
ylabel('Orden [pasos]');
grid on;


%% 7. Ajuste interactivo del PID
% G: planta identificada con los ensayos.
% C: controlador calculado en la sección 5.
disp('Ganancias originales del controlador:');
disp(table(C.Kp, C.Ki, C.Kd, C.Tf, ...
    'VariableNames', {'Kp', 'Ki', 'Kd', 'Tf'}));

pidTuner(G, C);


%% 8. Comparar después de exportar C_ajustado desde PID Tuner
% Ejecutar solo esta sección, porque el "clear" al inicio del script
% borraría el controlador recién exportado.

ganancias = table( ...
    [C.Kp; C_ajustado.Kp], [C.Ki; C_ajustado.Ki], ...
    [C.Kd; C_ajustado.Kd], [C.Tf; C_ajustado.Tf], ...
    'VariableNames', {'Kp','Ki','Kd','Tf'}, ...
    'RowNames', {'Original','Ajustado'});
disp(ganancias);

% Referencia -> posición, con derivada sobre la medición.
T_original = minreal(G * pid(C.Kp, C.Ki) * feedback(1, G*C));
T_ajustado = minreal(G * pid(C_ajustado.Kp, C_ajustado.Ki) * ...
                     feedback(1, G*C_ajustado));

t = (0:0.02:25)';
figure;
plot(t, 37.5 + step(T_original,t), 'b--', ...
     t, 37.5 + step(T_ajustado,t), 'r-', 'LineWidth', 1.5);
yline(38.5, ':k', 'Referencia');
xlabel('Tiempo [s]');
ylabel('Posición de la bola [cm]');
legend('PID original','PID ajustado','Location','best');
grid on;
