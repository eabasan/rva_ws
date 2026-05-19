"""
implement here your path planning method
"""

import math
import heapq
from nav_msgs.msg import OccupancyGrid


class Planner:
    def __init__(self, costmap):
        """ 
        Initialize a map from a ROS costmap
        
        costmap: ROS costmap
        """
        # Copy the map metadata
        self.resolution = costmap.info.resolution
        self.min_x = costmap.info.origin.position.x
        self.min_y = costmap.info.origin.position.y
        self.y_width = costmap.info.height
        self.x_width = costmap.info.width
        self.max_x = self.min_x + self.x_width *self.resolution
        self.max_y = self.min_y + self.y_width *self.resolution
        print("min corner x: %.2f m, y: %.2f m" % (self.min_x, self.min_y))
        print("max corner x: %.2f m, y: %.2f m" % (self.max_x, self.max_y))
        print("Resolution: %.3f m/cell" % self.resolution)
        print("Width: %i cells, height: %i cells" % (self.x_width, self.y_width))

        # Copy the actual map data from the map
        x = 0
        y = 0
        # obstacle map generation
        self.obstacle_map = [[False for _ in range(self.y_width)]
                             for _ in range(self.x_width)]
        obstacles = 0
        # CORRECCIÓN: Indexación Row-Major correcta alineada con ROS 2
        for x in range(self.x_width):
            for y in range(self.y_width):
                # En ROS, el índice plano se calcula como x + y * ancho_del_mapa
                index = x + (y * self.x_width)
                if index < len(costmap.data):
                    value = costmap.data[index]
                    if value > 90:  # Umbral de obstáculo letal
                        obstacles += 1
                        self.obstacle_map[x][y] = True
        print("Loaded %d obstacles"%(obstacles))

        # NOTE: alternatively, instead of computing a binary
        # obstacle map, you can try to store directly the costmap
        # values and use them as costs.

    class Node:
        def __init__(self, cx, cy, cost, parent):
            self.x_cell = cx  # x index in the obstacle grid
            self.y_cell = cy  # y index in the obstacle grid

            # TODO: add the node costs that you may need
            self.cost = cost # g: coste acumulado desde el inicio
            # self.g?
            # self.f?

            self.parent = parent  # index of the previous Node

        # Necesario para que heapq pueda comparar nodos por su valor de coste
        def __lt__(self, other):
            return self.cost < other.cost

    def plan(self, sx, sy, gx, gy):
        """
        TODO: Fill with your search method        
        input:
            sx: start x position [m]
            sy: start y position [m]
            gx: goal x position [m]
            gx: goal x position [m]

        output:
            rx: x position list of the final path
            ry: y position list of the final path
        """

        # first check if we are already very close
        d = math.sqrt((gx-sx)*(gx-sx) + (gy-sy)*(gy-sy))
        if d <= self.resolution:
            return None

        # create the start node and the goal node
        start_cell_x, start_cell_y = self.real2cell(sx, sy)  
        start_node = self.Node(start_cell_x, start_cell_y, 0.0, -1)
        goal_cell_x, goal_cell_y = self.real2cell(gx, gy)
        goal_node = self.Node(goal_cell_x, goal_cell_y, 0.0, -1)

        # check if the positions are valid (no obstacle)
        if (not self.node_is_valid(start_node)):
            print("Error: start position not valid!!")
            return None

        if (not self.node_is_valid(goal_node)):
            print("Error: goal position not valid!!")
            return None

        # TODO: fill the rest of the function

        # Movimientos posibles: 8 direcciones (vecinos en la rejilla)
        motions = [
            ( 1,  0, 1.0),               # derecha
            (-1,  0, 1.0),               # izquierda
            ( 0,  1, 1.0),               # arriba
            ( 0, -1, 1.0),               # abajo
            ( 1,  1, math.sqrt(2)),      # diagonal derecha-arriba
            (-1,  1, math.sqrt(2)),      # diagonal izquierda-arriba
            ( 1, -1, math.sqrt(2)),      # diagonal derecha-abajo
            (-1, -1, math.sqrt(2)),      # diagonal izquierda-abajo
        ]

        # open_list: cola de prioridad ordenada por el coste acumulado (cost)
        open_list = []
        heapq.heappush(open_list, start_node)

        # closed_set: celdas ya expandidas  →  clave: (x, y), valor: Node
        closed_set = {}

        # all_nodes: mejor coste conocido para cada celda  →  clave: (x, y)
        all_nodes = {(start_cell_x, start_cell_y): start_node}

        while open_list:
            # Extraer el nodo con menor coste acumulado
            current = heapq.heappop(open_list)
            current_key = (current.x_cell, current.y_cell)

            # Si ya fue expandido, ignorar (pueden quedar duplicados en el heap)
            if current_key in closed_set:
                continue

            closed_set[current_key] = current

            # Comprobar si hemos llegado al goal
            if current.x_cell == goal_cell_x and current.y_cell == goal_cell_y:
                break

            # Expandir vecinos en las 8 direcciones
            for dx, dy, move_cost in motions:
                nx = current.x_cell + dx
                ny = current.y_cell + dy
                neighbor_key = (nx, ny)

                if neighbor_key in closed_set:
                    continue

                # FILTRO DE SEGURIDAD: Impedir que índices fuera de la matriz
                # llamen a node_is_valid y provoquen un IndexError silencioso.
                if nx < 0 or nx >= self.x_width or ny < 0 or ny >= self.y_width:
                    continue

                new_cost = current.cost + move_cost
                neighbor = self.Node(nx, ny, new_cost, current_key)

                if not self.node_is_valid(neighbor):
                    continue

                # Solo actualizar si mejoramos el coste conocido para esta celda
                if neighbor_key in all_nodes and new_cost >= all_nodes[neighbor_key].cost:
                    continue

                all_nodes[neighbor_key] = neighbor
                heapq.heappush(open_list, neighbor)

        # store you path points here
        rx = [] 
        ry = [] 

        goal_key = (goal_cell_x, goal_cell_y)
        if goal_key not in closed_set:
            print("No path found!")
            return None

        current = all_nodes[goal_key]
        while current is not None:
            real_x, real_y = self.cell2real(current.x_cell, current.y_cell)
            rx.append(real_x)
            ry.append(real_y)

            # Si el padre es -1, significa que hemos llegado al nodo de inicio
            if current.parent == -1:
                break
            current = all_nodes[current.parent]

        rx.reverse()
        ry.reverse()

        # return the path
        return rx, ry

    # Transform map coordinates in meters
    # to cell indexes in the grid
    def real2cell(self, rx, ry):
        cellx = round((rx - self.min_x) / self.resolution)
        celly = round((ry - self.min_y) / self.resolution)
        return cellx, celly

    # Tranform cell indexes of the grid
    # to map coordinates in meters
    def cell2real(self, cx, cy):
        rx = cx * self.resolution + self.min_x
        ry = cy * self.resolution + self.min_y
        return rx, ry

    def node_is_valid(self, node):

        # check that the node is inside the grid limits
        rx, ry = self.cell2real(node.x_cell, node.y_cell)
        if rx < self.min_x:
            return False
        if ry < self.min_y:
            return False
        if rx >= self.max_x:
            return False
        if ry >= self.max_y:
            return False

        # check if the cell is an obstacle
        if self.obstacle_map[int(node.x_cell)][int(node.y_cell)]:
            return False

        return True
