"""
Amazon Robotics Hackathon - Routing API

This module defines the routing API for the Amazon Robotics Hackathon.
Students will implement the route_package function in this module.

*****IMPORTANT*****
Team name: Team ROE 
Email address: rjmadeleka@mun.ca, ogadegun@mu.ca, cndukanwagbo@mun.ca
*******************
"""

from typing import Optional, Dict, List
import heapq
from ar_hackathon.models.game_state import GameState
from ar_hackathon.models.package import Package
from ar_hackathon.models.connection import Connection

def dijkstra(
    start: str, goal: str, connections: List[Connection]
) -> Optional[List[Connection]]:
    """
    Dijkstra's algorithm for shortest path, respecting connection weights 
    and available bandwidth.
    """
    graph: Dict[str, List[Connection]] = {}
    for conn in connections:
        if conn.available_bandwidth is None or conn.available_bandwidth > 0:
            graph.setdefault(conn.from_fc, []).append(conn)
    
    pq = [(0, start, [])]  # (distance, node, path)
    visited = {start: 0}
    
    while pq:
        dist, node, path = heapq.heappop(pq)
        
        if node == goal:
            return path
        
        for conn in graph.get(node, []):
            new_cost = dist + conn.weight
            if conn.to_fc not in visited or new_cost < visited[conn.to_fc]:
                visited[conn.to_fc] = new_cost
                heapq.heappush(pq, (new_cost, conn.to_fc, path + [conn]))
    
    return None


def route_package(state: GameState, package: Package) -> Optional[str]:
    """
    Determine the next FC to route a package to.
    
    This is the function that students will implement. The game engine will call
    this function for each package at each time step to determine where to route it.
    
    Args:
        state: GameState object containing the current state of the network
        package: Package object containing information about the package
        
    Returns:
        next_fc_id: ID of the next FC to route the package to, or None to stay at current FC
    """
    # Student implementation here
    # Already at destination
    if package.current_fc == package.destination_fc:
        return None
    
    # Find shortest path from current to destination
    path = dijkstra(package.current_fc, package.destination_fc, state.connections)
    
    if path:
        next_conn = path[0]
        return next_conn.to_fc  # immediate next step
    else:
        return None
    
