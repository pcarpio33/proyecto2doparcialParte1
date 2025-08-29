# Planificador de Trayectorias Globales Theta*/ RRT
## INTRODUCION
**Autor:** Pedro Carpio

Este proyecto corresponde al **Segundo Parcial de la materia de Vehiculos no Tripulados**.  
El objetivo principal del proyecto es la implementacion de un **planificador de pista** para encontrar mejores rutas en un entorno simulado.


<p align="center">
  <img src="https://github.com/user-attachments/assets/b6c4751c-ce1e-402c-877c-8ca36d5911df" alt="d_star_lite_python" width="300">
</p>

<p align="center"><b>Figura 1:</b> Ejemplo de planificación con D* Lite</p>

Para el proyecto se implementaran dos planificadores de rutas: 
- **Theta\***: genera trayectorias más cortas y suaves usando línea de visión.  
- **RRT**: explora aleatoriamente el espacio construyendo un árbol hasta la meta.  


Para la realizacion de prueba `YAML + PNG`, realizar la binarización, aplicar reducción de resolución (*downsampling*), convertir a formato de cuadrícula, ejecutar varios algoritmos de planificación y exportar el camino generado en un archivo `.csv`.

---

## Requisitos tecnicos de software

- Python 3.8 o superior
- pip
- `python3-venv` (para crear entornos virtuales)
- Sistema operativo Linux (probado en Ubuntu 22.04)

---

## Requisitos de simulacion

- Clonacion del repositorio
- archivo de pista ( .png y .yaml) para su evaluacion.
- directorio de workspace

---

## Preparacion del entorno de trabajo

### 1. Instalar librería para crear entornos virtuales (si no está instalada)

```bash
sudo apt update
sudo apt install python3-venv
```

### 2. Clonar el repositorio

```bash
git clone https://github.com/pcarpio33/proyecto2doparcialParte1.git
cd Global_Planner
```
(nota: El repositorio debe clonarse en la carpeta a trabajar)
### 3. Crear el entorno virtual y activarlo

```bash
python3 -m venv venv
source venv/bin/activate
```

### 4. Instalar dependencias

```bash
pip install --upgrade pip
pip install -r requirements.txt
```

### 5. moverse a la carpeta de trabajo

```bash
cd f1tenth
```
(nota: Los archivos de pista deben ir en esta carpeta)

## Prueba del planificador tetha* (distancia de muestreo 0.5m y 1.0m)

Para realizar esta prueba debemos ejecutar la siguiente linea: 

```bash
python3 f1tenthProy1.py
```
Donde ejecutamos el archivo `f1tenthProy1`. Este archivo contiene el algoritmo de planificacion theta*, en el cual se ingresan las variables como el punto de inicio y la meta del mapa en coordenadas, tambien posee varias funciones para el acondicionamiento del planificador. De este archivo podemos obtener como resultado la mejor ruta dada por el algoritmo y asignar la distancia entre waypoints por medio de la variable `TARGET_D` que en este caso es de 0.5. Ademnas con la variable `downsample_factor` se cambia la escala del mapa original para aumentar los bordes de la pista a cambio de una menor resolucion.

<p align="center">
  <img width="908"  alt="prueba1" src="https://github.com/user-attachments/assets/ed97976b-ca0c-4deb-8565-163f7a974827" />
</p>
<p align="center"><b>Figura 2:</b> planificación de Tetha*</p>

Al cerrar la grafica obtenemos como resultado los waypoints con una distancia de 0.5m.
<p align="center">
  <img width="908" alt="prueba1_1" src="https://github.com/user-attachments/assets/ffa3025b-f175-4c81-aaa4-b08448351fc2" />
</p>
<p align="center"><b>Figura 2:</b> Tetha* con 0.5 m de waypoints </p>

Para ver el resultado si cambiamos los waypoints a una distancia de 1m, ejecutamos el siguiente comando con un archivo python ya preparado.
```bash
python3 f1tenthProy2.py
```
Donde es el mismo archivo con la variable `TARGET_D` a 1.0.
<p align="center">
<img width="908"  alt="prueba2" src="https://github.com/user-attachments/assets/8c569a67-39f2-4289-9d5a-fb17e5232e5f" />
</p>
<p align="center"><b>Figura 3:</b> Tetha* con 1.0 m de waypoints </p>

Cualquiera de los dos codigos ejecutados genera dos archivos csv.
- El primer archivo se llama `thetastar_path_real.csv` donde se guardan los waypoints netos del algoritmo de planificacion tetha*
- El segundo archivo se llama `thetastar_resampled_0.50m.csv` o `thetastar_resampled_1.00m.csv` dependiendo de cual se ejecuto. Este archivo contiene los waypoints a la distancia asignada.
(NOTA: Por naturaleza del algoritmo de planificacion theta* no se puede hacer un waypoints de distancia fija, ya que este siempre busca la distancia mas lejana por lo tanto los puntos guardados no son constantes y por ende se utilizo otras funciones que agregan los puntos de muestreo extras a la planificacion original de `thetastar_path_real.csv`).

## Generacion de curvas de  tetha* (distancia de muestreo 0.5m y 1.0m).

Una vez obtenido los dos archivos de los waypoints, se busca como objetivo suavizar la trayectoria obtenida mediante algoritmos de generacion de curvas. 
En nuestro caso lo realizaremos con el metodo BSpline. Para ver el resultado del suavizado tanto de la distancia de 0.5 a 1 metro de waypoints vamos a ejecutar los siguientes archivos de python.

-suavizado de 0.5m
```bash
python3 Proy1suavizado.py
```
<p align="center">
<img width="2418" height="1209" alt="suavizado1" src="https://github.com/user-attachments/assets/32199ddc-25a1-4def-a581-3364b011f952" />
</p>
<p align="center"><b>Figura 4:</b> Suavizado de Tetha* con 1.0 m de waypoints </p>


-suavizado de 1.0m
```bash
python3 Proy2suavizado.py
```
<p align="center">
  <img width="2418" height="1209" alt="suavizado2" src="https://github.com/user-attachments/assets/95ba87ec-58b4-4532-a796-615ab4d6b4f8" />
</p>
<p align="center"><b>Figura 5:</b>Suavizado de Tetha* con 1.0 m de waypoints </p>

estos dos arcvhivos leen los puntos anteriormente guardados en un archivo CSV, luego elimina los que sobran para simplificar la trayectoria. Después, aplica un suavizado con curvas B-Spline para que la ruta sea más continua y sin quiebres bruscos. Finalmente, agrega un ajuste suave que evita que la nueva ruta se desvíe demasiado de la original, y guarda el resultado en otro archivo CSV junto con una gráfica comparativa.

## Prueba del planificador RRT (distancia de muestreo 0.5m y 1.0m)

Para realizar esta prueba debemos ejecutar la siguiente linea: 

Sin grafico
```bash
python3 f1tenthProy3.py
```
Con grafico
```bash
python3 f1tenthProy3grafico.py
```

(NOTA: Se realizaron dos archivos los cuales se obtienen la planificacion del RRT, la diferencia radica en que uno abre la grafica resultante de la simulacion mientras que la otra se obtienen los resultados del CSV directamente, esto se hizo porque realizar este metodo es muy pesado tomando alrededor de 6 a 10 minutos de ejecucion)
<p align="center">
  <img width="908"  alt="planningrrt" src="https://github.com/user-attachments/assets/f7ed6ffd-9126-424f-87f3-5e433b472aa5" />
</p>
<p align="center"><b>Figura 6:</b>lanificación de RRT</p>

Para realizar la planificacion con 0.5 y 1 metro de distancia se realizo dos archivos python que leeran el archivo csv generado por el planificador neto, estos generaran los waypoints correspondientes.

Distancia 0.5 m
```bash
python3 f1tenthProy4.py
```

<p align="center">
  <img width="900" alt="rrt_0 50m" src="https://github.com/user-attachments/assets/4db04fc4-cbb1-4f75-8319-a8e4fb9289ae" />
</p>
<p align="center"><b>Figura 7:</b>lanificación de RRT con distancia de 0.5 m</p>

Distancia 1.0 m
```bash
python3 f1tenthProy5.py
```

<p align="center">
  <img width="900" alt="rrt_1 00m" src="https://github.com/user-attachments/assets/989e81ec-3754-421e-b29b-f9d97d9604ef" />
</p>
<p align="center"><b>Figura 8:</b>lanificación de RRT con distancia de 1.0 m</p>

## Generacion de curvas de RRT (distancia de muestreo 0.5m y 1.0m).

Finalmente se aplica el mismo algoritmo usado en theta* para el suavizado de la trayectoria en RRT, en este caso se ha dejado dos archivos ya listos.

Suavizado de  0.5 m

```bash
python3 Proy3suavizado.py
```
<p align="center">
  <img width="900" alt="suavizado3" src="https://github.com/user-attachments/assets/88828ac2-3c17-423d-b895-2cdb003e9e4b" />
</p>
<p align="center"><b>Figura 9:</b>lanificación de RRT con suavizado 0.5</p>

Suavizado de 1.0 m

```bash
python3 Proy4suavizado.py
```
<p align="center">
  <img width="900" alt="suavizado4" src="https://github.com/user-attachments/assets/ed0f9db1-4acf-4a0f-8703-08c63ca9094d" />
</p>
<p align="center"><b>Figura 10:</b>lanificación de RRT con suavizado 1.0</p>

## Conclusiones y recomendaciones

* Se puede evidenciar tanto por fiabilidad y por practicidad que la planificacion de trayectoria con Tetha* es mucho mejor que el metodo de RRT. Si bien es cierto que los dos algoritmos cumplen su objetivo de llegar a una meta, el consumo de recursos del RRT es demasiado alto e inclusive muy lento llegando a demorar en su convergencia mas de 5 minutos, mientras que el metodo Tetha* es mas rapido de acuerdo a su naturaleza que siempre busca asignar el waypoint mas alejado. Ademas consideranto que el RRT hace varias rammificaciones de una linea principal, ocaciona que aveces considere puntos muy cercanos a las barreras y eso dificulta enormemente el suavizado como se pueden observar en las imagenes.

* Como recomendacion para mejorar el suavizado en las zonas del RRT se deberia cambiar los pasos realizados por el metodo de genracion de curvas, este esta dispuesto con un valor de 0.01 pero al cambiarle tambien afecta en su suavizado.

* En caso de querer probar otro mapa debera realizarse su modificacion tanto del archivo png como el yaml para poder colocar una barrera que marque el inicio y el fin de la pista, generalmente se usa la aplicacion GIMP. Mientras que para conocer los puntos finales se tendra que hacer un proceso de odometria con su simulacion en Rviz con f1tenth, en caso de no poder hacerlo, se podria experimentar con pequenas variaciones de desplazamiento entre el punto de partida.

## Video evidencia

### GENERAL

https://www.youtube.com/watch?v=HIKelG4qCYQ

### PARTE A

*La trayectoria siendo generada con el planificador asignado con waypoints a una distancia de 0.5 metros: https://youtu.be/lzEqgRAyLKY

*La trayectoria siendo generada con el planificador asignado con waypoints a una distancia de 1 metro: https://youtu.be/aPvT4GB0h1c

*La trayectoria siendo generada con el planificador RRT con waypoints a una distancia de 0.5 metros: https://youtu.be/XHn1rGZkDaY

*La trayectoria siendo generada con el planificador RRT con waypoints a una distancia de 1 metro: https://youtu.be/E_gj61FAoyU

### PARTE B

*El suavizado de la trayectoria generada con el planificador asignado con waypoints a una distancia de 0.5 metros: https://youtu.be/320JPhvbY9M

*El suavizado de la trayectoria generada con el planificador asignado con waypoints a una distancia de 1 metro: https://youtu.be/WESMoFW7OTM

*El suavizado de la trayectoria generada con RRT con waypoints a una distancia de 0.5 metros: https://youtu.be/wPto6L3OxEU

*El suavizado de la trayectoria generada con RRT con waypoints a una distancia de 1 metro: https://youtu.be/Sqy0W6pDZnw

