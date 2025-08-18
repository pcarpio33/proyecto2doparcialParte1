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
git clone https://github.com/widegonz/Global_Planner.git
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
<p align="center"><b>Figura 2:</b> Tetha* con 1.0 m de waypoints </p>

Cualquiera de los dos codigos ejecutados genera dos archivos csv.
- El primer archivo se llama `thetastar_path_real.csv` donde se guardan los waypoints netos del algoritmo de planificacion tetha*
- El segundo archivo se llama `thetastar_resampled_0.50m.csv` o `thetastar_resampled_1.00m.csv` dependiendo de cual se ejecuto. Este archivo contiene los waypoints a la distancia asignada.
(NOTA: Por naturaleza del algoritmo de planificacion theta* no se puede hacer un waypoints de distancia fija, ya que este siempre busca la distancia mas lejana por lo tanto los puntos guardados no son constantes y por ende se utilizo otras funciones que agregan los puntos de muestreo extras a la planificacion original de `thetastar_path_real.csv`).

Se genera un archivo astar_path_real.csv con el camino óptimo en coordenadas del mundo real:

```bash
x,y
-1.73,2.12
-1.67,2.06
...
```
