package dataStructures;

import java.util.ArrayList;

import columnGeneration.Master;
import parameters.GlobalParameters;
import columnGeneration.CG;
import pricingProblem.PricingProblem_Handler;

public class CustomerNode extends Node implements Cloneable{

	/**
	 * Total flow to a node (how many routes visit the node at a given bap iteration)
	 */
	public double total_flow_to_node;
	
	/**
	 * This method creates a new customer node
	 * @param i id
	 * @param x x coordinate
	 * @param y y coordinate
	 * @param e early arrival time
	 * @param l late arrival time
	 * @param s service time
	 */
	public CustomerNode(int i,double x, double y, double e,double l, double s,String ty, double rew) {
		
		id = i;
		coor_x = x;
		coor_y = y;
		tw_a = e;
		tw_b = l;
		service = s;
		subsetRow_ids = new ArrayList<Integer>();
		type = ty;
		reward = rew;
		
		// Arcs:
		
		forwardStar = new ArrayList<Arc>();
		forwardStar_drive = new ArrayList<Arc>();
		forwardStar_walk = new ArrayList<Arc>();
		firstTime_drive = true;
		firstTime_walk = true;
		firstTime = true;
		
	}

	@Override
	public void pulseBound_driving(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int root) {
		// If the node is visited for the first time, sort the outgoing arcs array 
		
				if(this.firstTime_drive==true){
					this.firstTime_drive=false;
					this.SortD(this.forwardStar_drive);
					
				}
				
				// If the node is reached before the lower time window wait until the beginning of the time window
				
				if(weights[2] < this.tw_a) {
					weights[4] += this.tw_a - weights[2];
					weights[2] = this.tw_a;
				}
				
				// Try to prune pulses with the pruning strategies: cycles, feasibility, bounds, and rollback
				
				if(!PricingProblem_Handler.isStop() && GraphManager.visited[id] == 0 
						&& weights[2] <= this.tw_b
						&& (weights[0]+calcBoundPhaseI(weights[2],root))<GraphManager.bestCost[root]- Math.pow(10,-GlobalParameters.PRECISION)
						&& !rollback_driving(path,weights[0],weights[2])
						) {
					
					// If the pulse is not pruned add it to the path
						
						GraphManager.visited[id] = 1;
						path.add(id);
					
					// Evaluate all the outgoing driving arcs:
						
					for(Arc arc : this.forwardStar_drive) {
						
						// Update the weights:
						
							double[] newWeights = new double[8];
							newWeights[0] = weights[0] + arc.getReduced_cost(); //Reduced cost
							newWeights[1] = weights[1] + arc.getCost(); //Cost
							newWeights[2] = weights[2] + arc.getTime() + arc.getTail().service; //Time
							newWeights[3] = weights[3]; //Load
							newWeights[4] = weights[4]; //Waiting time
							newWeights[5] = weights[5]; //Walking distance
							newWeights[6] = weights[6]; //Subtour time
							newWeights[7] = weights[7] + (type.equals("OnDemand") ? 1:0); // Number of on-demand tasks served
							
						// Head of the arc
							
							int arcHead = arc.getHead().id;
							
						// Check for feasibility:
							
							if(CG.isForbidden[id][arcHead][0] == 0
									&& newWeights[2] <= arc.getHead().tw_b
									
									&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
									) {
								
								
								// If the head of the arc is the final node, pulse the final node	
								
								if(arcHead == GraphManager.end_depot.id) {
									
									GraphManager.end_depot.pulseBound_driving(newWeights,path,pathM,root);
									
								}else {

									// Pulse the head node:
									
									arc.getHead().pulseBound_driving(newWeights,path,pathM,root);
			
								}
								
							}
							
					}
					
					// Remove the explored node from the path
					path.remove((path.size() - 1));
					GraphManager.visited[id] = 0;
					
				}
				 
	}

	@Override
	protected void pulseMT_driving(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int thread)
			throws InterruptedException {
		
		// Check if we can stop the pulse heuristically:
		
					if(PricingProblem_Handler.getPruneHarder() == 0 && (System.nanoTime()-PricingProblem_Handler.getITime())/1000000000 > GlobalParameters.TIME_LIMIT_PULSE_SEC && !PricingProblem_Handler.isStop()){
						PricingProblem_Handler.setStop(true);
					}
					
				// If the node is visited for the first time, sort the outgoing arcs array 
								
					if(this.firstTime_drive==true){
						this.firstTime_drive=false;
						this.SortD(this.forwardStar_drive);
					}
				
				// If the node is reached before the lower time window wait until the beginning of the time window
					
					if(weights[2] < this.tw_a) {
						weights[4] += this.tw_a - weights[2];
						weights[2] = this.tw_a;
					}
					
				// Try to prune pulses with the pruning strategies: cycles, feasibility, bounds, and rollback
					
					if(!PricingProblem_Handler.isStop() && GraphManager.visitedMT[id][thread] == 0 
							&& weights[2] <= this.tw_b
							&& (weights[0]+calcBoundPhaseII(weights[2]))<GraphManager.PrimalBound- Math.pow(10,-GlobalParameters.PRECISION)
							&& !rollback_driving(path,weights[0],weights[2])
							) {
					
						
						// If the pulse is not pruned add it to the path
						
							GraphManager.visitedMT[id][thread]=1;
							path.add(id);	
					
						// Evaluate all the outgoing driving arcs:
						
							for(Arc arc : this.forwardStar_drive) {
								
								// Update the weights:
								
									double[] newWeights = new double[8];
									newWeights[0] = weights[0] + arc.getReduced_cost(); //Reduced cost
									newWeights[1] = weights[1] + arc.getCost(); //Cost
									newWeights[2] = weights[2] + arc.getTime() + arc.getTail().service; //Time
									newWeights[3] = weights[3]; //Load
									newWeights[4] = weights[4]; //Waiting time
									newWeights[5] = weights[5]; //Walking distance
									newWeights[6] = weights[6]; //Subtour time
									newWeights[7] = weights[7] + (type.equals("OnDemand") ? this.reward:0); // Number of on-demand tasks served
									
								// Head of the arc
									
									int arcHead = arc.getHead().id;
									
								// Check for feasibility:
									
									if(CG.isForbidden[id][arcHead][0] == 0
											&& newWeights[2] <= arc.getHead().tw_b
											
											&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
											//&& !arc.getHead().pruneBySkills(skillset)
											) {
										
										
										
										
										// If the head of the arc is the final node, pulse the final node	
										
										if(arcHead == GraphManager.end_depot.id) {
											
											GraphManager.end_depot.pulseMT_driving(newWeights,path,pathM,thread);
											
										}else {
											
											// Update cuts info
											
											for(Integer id_cut:arc.getHead().subsetRow_ids) {
												if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+thread)) {
													PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread)+1);
						
													if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread) == 2) {
														newWeights[0] = newWeights[0] - Master.getDuals_subset().get(id_cut);
													}
												}
											}
											
											// Pulse the head node:
											
											arc.getHead().pulseMT_driving(newWeights,path,pathM,thread);
					
											// Update cuts info
											
											for(Integer id_cut:arc.getHead().subsetRow_ids) {
												if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+thread)) {
													
													PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread)-1);
												}
											}
										}
										
										
										
									}
								
						}
						
						// Remove the explored node from the path
						path.remove((path.size() - 1));
						GraphManager.visitedMT[id][thread] = 0;
						
					}
	}

	@Override
	public void pulseBound(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int root) {
		// If the node is visited for the first time, sort the outgoing arcs array 
		
					if(this.firstTime==true){
						this.firstTime=false;
						this.Sort(this.forwardStar);
						
					}
					
					// If the node is reached before the lower time window wait until the beginning of the time window
					
					if(weights[2] < this.tw_a) {
						weights[4] += this.tw_a - weights[2];
						weights[2] = this.tw_a;
					}
					
					// Try to prune pulses with the pruning strategies: cycles, feasibility, bounds, and rollback
					
					if(!PricingProblem_Handler.isStop() && GraphManager.visited[id] == 0 
							&& weights[2] <= this.tw_b
							&& (weights[0]+calcBoundPhaseI(weights[2],root))<GraphManager.bestCost[root] - Math.pow(10,-GlobalParameters.PRECISION)
							&& !rollback(path,pathM,weights[0],weights[2])
							) {
						
						// If the pulse is not pruned add it to the path
							
							GraphManager.visited[id] = 1;
							path.add(id);
						
						// Evaluate all the outgoing driving arcs:
							
						for(Arc arc : this.forwardStar) {
							
							// Update the weights:
							
								double[] newWeights = new double[8];
								newWeights[0] = weights[0] + arc.getReduced_cost(); //Reduced cost
								newWeights[1] = weights[1] + arc.getCost(); //Cost
								newWeights[2] = weights[2] + arc.getTime() + arc.getTail().service; //Time
								newWeights[3] = weights[3]; //Load
								newWeights[4] = weights[4]; //Waiting time
								newWeights[5] = weights[5]; //Walking distance
								newWeights[6] = weights[6]; //Subtour time
								newWeights[7] = weights[7]+ (type.equals("OnDemand") ? this.reward:0); // Number of on-demand tasks served
								
							// Head of the arc
								
								int arcHead = arc.getHead().id;
								int arcType = arc.getT_mode();
								if(arcType == 2) {
									newWeights[5] += arc.getDistance();
									newWeights[6] += arc.getTime();
								}
								
							// Check for feasibility:
								
								if((CG.isForbidden[id][arcHead][0] == 0 || arcType == 2)
										&& (CG.isForbidden[id][arcHead][1] == 0 || arcType == 1)
										&& newWeights[2] <= arc.getHead().tw_b
										
										&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
										&& newWeights[5] <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT
										) {
									
									//Adds this arc to the pathM:
									
									if(arc.getT_mode() == 1) {
										pathM.add("("+arc.getTail().id+"-"+arc.getHead().id+")");
									}
									else if(arc.getT_mode() == 2) {
										pathM.add("("+arc.getTail().id+"_"+arc.getHead().id+")");
									}
									
									// If the head of the arc is the final node, pulse the final node	
									
									if(arcHead == GraphManager.end_depot.id) {
										
										GraphManager.end_depot.pulseBound(newWeights,path,pathM,root);
										
									}else {
										
										// Pulse the head node:
										
										if(arcType == 1) {
											arc.getHead().pulseBound(newWeights,path,pathM,root);
										}else {
											arc.getHead().pulseBound_parked(newWeights,path,pathM,root,id);
											
										}
										
									}
									
									pathM.remove(pathM.size()-1);
									
									
								}
								
						}
						
						// Remove the explored node from the path
						path.remove((path.size() - 1));
						GraphManager.visited[id] = 0;
						
					}
	}

	@Override
	protected void pulseBound_parked(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int root,
			int park) {
		// If the node is visited for the first time, sort the outgoing arcs array 
		
					if(this.firstTime_walk==true){
						this.firstTime_walk=false;
						this.SortW(this.forwardStar_walk);
						
					}
					
					// If the node is reached before the lower time window wait until the beginning of the time window
					
					if(weights[2] < this.tw_a) {
						weights[4] += this.tw_a - weights[2];
						weights[2] = this.tw_a;
					}
					
					// Try to prune pulses with the pruning strategies: cycles, feasibility, bounds, and rollback
					
					if(!PricingProblem_Handler.isStop() && GraphManager.visited[id] == 0 
							&& weights[2] <= this.tw_b
							&& !rollback_parked(path,pathM,weights[0],weights[2],park)
							&& weights[6] <= GlobalParameters.SUBTOUR_TIME_LIMIT
							) {
						
						// If the pulse is not pruned add it to the path
							
							GraphManager.visited[id] = 1;
							path.add(id);
						
						// Evaluate all the outgoing driving arcs:
							
						for(Arc arc : this.forwardStar_walk) {
							
							// Update the weights:
							
								double[] newWeights = new double[8];
								newWeights[0] = weights[0] + arc.getReduced_cost(); //Reduced cost
								newWeights[1] = weights[1] + arc.getCost(); //Cost
								newWeights[2] = weights[2] + arc.getTime() + arc.getTail().service; //Time
								newWeights[3] = weights[3]; //Load
								newWeights[4] = weights[4]; //Waiting time
								newWeights[5] = weights[5] + arc.getDistance(); //Walking distance
								newWeights[6] = weights[6] + arc.getTime() + arc.getTail().service; //Subtour time
								newWeights[7] = weights[7] + (type.equals("OnDemand") ? this.reward:0); // Number of on-demand tasks served
								
							// Head of the arc
								
								int arcHead = arc.getHead().id;
								int arcType = arc.getT_mode();
								
							// Check for feasibility:
								
								if((CG.isForbidden[id][arcHead][0] == 0 || arcType == 2)
										&& (CG.isForbidden[id][arcHead][1] == 0 || arcType == 1)
										//&& newWeights[2] <= arc.getHead().tw_b
										
										&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
										&& newWeights[5] <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT
										&& newWeights[6] <= GlobalParameters.SUBTOUR_TIME_LIMIT
										) {
									
									//Adds this arc to the pathM:
									
									if(arc.getT_mode() == 1) {
										pathM.add("("+arc.getTail().id+"-"+arc.getHead().id+")");
									}
									else if(arc.getT_mode() == 2) {
										pathM.add("("+arc.getTail().id+"_"+arc.getHead().id+")");
									}
									
									// Pulse the head node
									
									if(arcHead == park) {
										arc.getHead().pulseBound_unparked(newWeights, path, pathM, root);
									}else {
										arc.getHead().pulseBound_parked(newWeights, path, pathM, root,park);
									}
									
									pathM.remove(pathM.size()-1);
									
									
								}
								
						}
						
						// Remove the explored node from the path
						path.remove((path.size() - 1));
						GraphManager.visited[id] = 0;
						
					}
				
	}

	@Override
	protected void pulseBound_unparked(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int root) {
		// If the node is visited for the first time, sort the outgoing arcs array 
		
					if(this.firstTime_drive==true){
						this.firstTime_drive=false;
						this.SortD(this.forwardStar_drive);
						
					}
					
					// Try to prune pulses with the pruning strategies: bounds, and rollback
					
					if(!PricingProblem_Handler.isStop() 
							&& !rollback(path,pathM,weights[0],weights[2])
							) {
						
						// If the pulse is not pruned add it to the path
							
							path.add(id);
						
						// Evaluate all the outgoing driving arcs:
							
						for(Arc arc : this.forwardStar) {
							
							// Update the weights:
							
								double[] newWeights = new double[8];
								newWeights[0] = weights[0] + arc.getReduced_cost() + Master.getDuals_serveCustomersConstr().get(id) + (type.equals("OnDemand") ? this.reward:0); //Reduced cost
								newWeights[1] = weights[1] + arc.getCost(); //Cost
								newWeights[2] = weights[2] + arc.getTime(); //Time
								newWeights[3] = weights[3]; //Load
								newWeights[4] = weights[4]; //Waiting time
								newWeights[5] = weights[5]; //Walking distance
								newWeights[6] = 0; //Subtour time
								newWeights[7] = weights[7]; // Number of on-demand tasks served
								
							// Head of the arc
								
								int arcHead = arc.getHead().id;
								int arcType = arc.getT_mode();
								if(arcType == 2) {
									newWeights[5] += arc.getDistance();
									newWeights[6] += arc.getTime();
								}
								
							// Check for feasibility:
								
								if((CG.isForbidden[id][arcHead][0] == 0 || arcType == 2)
										&& (CG.isForbidden[id][arcHead][1] == 0 || arcType == 1)
										&& newWeights[2] <= arc.getHead().tw_b
										
										&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
										&& newWeights[5] <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT
										) {
									
									//Adds this arc to the pathM:
									
									if(arc.getT_mode() == 1) {
										pathM.add("("+arc.getTail().id+"-"+arc.getHead().id+")");
									}
									else if(arc.getT_mode() == 2) {
										pathM.add("("+arc.getTail().id+"_"+arc.getHead().id+")");
									}
									
									// If the head of the arc is the final node, pulse the final node	
									
									if(arcHead == GraphManager.end_depot.id) {
										
										GraphManager.end_depot.pulseBound(newWeights,path,pathM,root);
										
									}else {
									
										// Pulse the head node:
										
										if(arcType == 1) {
											arc.getHead().pulseBound(newWeights,path,pathM,root);
										}else {
											arc.getHead().pulseBound_parked(newWeights,path,pathM,root,id);
											
										}
										
									}
									
									pathM.remove(pathM.size()-1);
									
									
								}
								
						}
						
						// Remove the explored node from the path
						path.remove((path.size() - 1));
						
					}
	}

	@Override
	protected void pulseMT(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int thread)
			throws InterruptedException {

		// If the node is visited for the first time, sort the outgoing arcs array 
		
					if(this.firstTime==true){
						this.firstTime=false;
						this.Sort(this.forwardStar);
						
					}
					
					// If the node is reached before the lower time window wait until the beginning of the time window
					
					if(weights[2] < this.tw_a) {
						weights[4] += this.tw_a - weights[2];
						weights[2] = this.tw_a;
					}
					
					// Try to prune pulses with the pruning strategies: cycles, feasibility, bounds, and rollback
					
					if(!PricingProblem_Handler.isStop() && GraphManager.visitedMT[id][thread] == 0 
							&& weights[2] <= this.tw_b
							&& (weights[0]+calcBoundPhaseII(weights[2]))<GraphManager.PrimalBound- Math.pow(10,-GlobalParameters.PRECISION)
							&& !rollback(path,pathM,weights[0],weights[2])
							) {
		
						
						// If the pulse is not pruned add it to the path
							
							GraphManager.visitedMT[id][thread] = 1;
							path.add(id);
						
						// Evaluate all the outgoing driving arcs:
							
						for(Arc arc : this.forwardStar) {
							
							// Update the weights:
							
								double[] newWeights = new double[9];
								newWeights[0] = weights[0] + arc.getReduced_cost(); //Reduced cost
								newWeights[1] = weights[1] + arc.getCost(); //Cost
								newWeights[2] = weights[2] + arc.getTime() + arc.getTail().service; //Time
								newWeights[3] = weights[3]; //Load
								newWeights[4] = weights[4]; //Waiting time
								newWeights[5] = weights[5]; //Walking distance
								newWeights[6] = 0; //Subtour time
								newWeights[7] = weights[7] + (type.equals("OnDemand") ? this.reward:0); // Number of on-demand tasks served
								newWeights[8] = weights[8]; //Number of walking subtours
								
							// Head of the arc
								
								int arcHead = arc.getHead().id;
								int arcType = arc.getT_mode();
								if(arcType == 2) {
									newWeights[5] += arc.getDistance();
									newWeights[6] += arc.getTime();
									newWeights[8] += 1;
									
								}
								
								//if(id == 5 && arcHead == 17) {
								//	System.out.println("Parking at 5 towards 17 :"+weights[0]+" - "+path.toString()+" - "+pathM.toString());
								//}
								
							// Check for feasibility:
								
								if((CG.isForbidden[id][arcHead][0] == 0 || arcType == 2)
										&& (CG.isForbidden[id][arcHead][1] == 0 || arcType == 1)
										&& newWeights[2] <= arc.getHead().tw_b
										
										&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
										&& newWeights[5] <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT
										) {
									
									//if(id == 5 && arcHead == 17) {
									//	System.out.println("Parked at 5 towards 17 :"+weights[0]+" - "+path.toString()+" - "+pathM.toString());
									//}
									
									//Adds this arc to the pathM:
									
									if(arc.getT_mode() == 1) {
										pathM.add("("+arc.getTail().id+"-"+arc.getHead().id+")");
									}
									else if(arc.getT_mode() == 2) {
										pathM.add("("+arc.getTail().id+"_"+arc.getHead().id+")");
									}
									
									// If the head of the arc is the final node, pulse the final node	
									
									if(arcHead == GraphManager.end_depot.id) {
										
										GraphManager.end_depot.pulseMT(newWeights,path,pathM,thread);
										
									}else {
										
										// Update cuts info
										
										
											for(Integer id_cut:arc.getHead().subsetRow_ids) {
												if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+thread)) {
													PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread)+1);
													
													if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread) == 2) {
														newWeights[0] = newWeights[0] - Master.getDuals_subset().get(id_cut);
													}
												}
											}
										
										
										// Pulse the head node:
										
										if(arcType == 1) {
											arc.getHead().pulseMT(newWeights,path,pathM,thread);
										}else {
											arc.getHead().pulseMT_parked(newWeights,path,pathM,thread,id);
											
										}
										
										// Update cuts info
										
										for(Integer id_cut:arc.getHead().subsetRow_ids) {
											if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+thread)) {
												PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread)-1);

											}
										}
										
									}
									
									pathM.remove(pathM.size()-1);
									
									
								}
								
						}
						
						// Remove the explored node from the path
						path.remove((path.size() - 1));
						GraphManager.visitedMT[id][thread] = 0;
						
					}
	}

	@Override
	protected void pulseMT_parked(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int thread,
			int park) throws InterruptedException {
		
		// If the node is visited for the first time, sort the outgoing arcs array 
		
					if(this.firstTime_walk==true){
						this.firstTime_walk=false;
						this.SortW(this.forwardStar_walk);
						
					}
				
					
					// If the node is reached before the lower time window wait until the beginning of the time window
					
					if(weights[2] < this.tw_a) {
						weights[4] += this.tw_a - weights[2];
						weights[2] = this.tw_a;
						
					}
					
					// Try to prune pulses with the pruning strategies: cycles, feasibility, bounds, and rollback
					
					if(!PricingProblem_Handler.isStop() && GraphManager.visitedMT[id][thread] == 0 
							&& weights[2] <= this.tw_b
							&& !rollback_parked(path,pathM,weights[0],weights[2],park)
							&& weights[6] <= GlobalParameters.SUBTOUR_TIME_LIMIT
							) {
						
						// If the pulse is not pruned add it to the path
							
							GraphManager.visitedMT[id][thread] = 1;
							path.add(id);
						
						// Evaluate all the outgoing driving arcs:
							
						for(Arc arc : this.forwardStar_walk) {
							
							// Update the weights:
							
								double[] newWeights = new double[9];
								newWeights[0] = weights[0] + arc.getReduced_cost(); //Reduced cost
								newWeights[1] = weights[1] + arc.getCost(); //Cost
								newWeights[2] = weights[2] + arc.getTime() + arc.getTail().service; //Time
								newWeights[3] = weights[3]; //Load
								newWeights[4] = weights[4]; //Waiting time
								newWeights[5] = weights[5] + arc.getDistance(); //Walking distance
								newWeights[6] = weights[6] + arc.getTime() + arc.getTail().service; //Subtour time
								newWeights[7] = weights[7]+ (type.equals("OnDemand") ? this.reward:0); // Number of on-demand tasks served
								newWeights[8] = weights[8]; //# of walking subtours
								
							// Head of the arc
								
								int arcHead = arc.getHead().id;
								int arcType = arc.getT_mode();
								
							// Check for feasibility:
							
								if((CG.isForbidden[id][arcHead][0] == 0 || arcType == 2)
										&& (CG.isForbidden[id][arcHead][1] == 0 || arcType == 1)
										//&& newWeights[2] <= arc.getHead().tw_b
										
										&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
										&& newWeights[5] <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT
										&& newWeights[6] <= GlobalParameters.SUBTOUR_TIME_LIMIT
										) {
									
									//Adds this arc to the pathM:
									
									if(arc.getT_mode() == 1) {
										pathM.add("("+arc.getTail().id+"-"+arc.getHead().id+")");
									}
									else if(arc.getT_mode() == 2) {
										pathM.add("("+arc.getTail().id+"_"+arc.getHead().id+")");
									}
									
									// Update cuts info
									
									if(arcHead != park) {
										for(Integer id_cut:arc.getHead().subsetRow_ids) {
											if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+thread)) {
												PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread)+1);
					
												if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread) == 2) {
													newWeights[0] = newWeights[0] - Master.getDuals_subset().get(id_cut);
												}
											}
										}
									} 
									
									// Pulse the head node
									
									if(arcHead == park) {
										arc.getHead().pulseMT_unparked(newWeights, path, pathM,thread);
									}else {
										arc.getHead().pulseMT_parked(newWeights, path, pathM,thread,park);
									}
									
									
									
									// Update cuts info
									
									if(arcHead != park) {
										for(Integer id_cut:arc.getHead().subsetRow_ids) {
											if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+thread)) {
												PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread)-1);
					
												
											}
										}
									}
									
									pathM.remove(pathM.size()-1);
									
									
								}
								
						}
						
						// Remove the explored node from the path
						path.remove((path.size() - 1));
						GraphManager.visitedMT[id][thread] = 0;
						
					}
	}

	@Override
	protected void pulseMT_unparked(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int thread)
			throws InterruptedException {
		
		// If the node is visited for the first time, sort the outgoing arcs array 
		
					if(this.firstTime_drive==true){
						this.firstTime_drive=false;
						this.SortD(this.forwardStar_drive);
						
					}
					
					// Try to prune pulses with the pruning strategies: bounds, and rollback
					
					if(!PricingProblem_Handler.isStop() 
							&& !rollback(path,pathM,weights[0],weights[2])
							) {
						
						// If the pulse is not pruned add it to the path
							
							path.add(id);
						
						// Evaluate all the outgoing driving arcs:
							
						for(Arc arc : this.forwardStar) {
							
							// Update the weights:
							
								double[] newWeights = new double[9];
								newWeights[0] = weights[0] + arc.getReduced_cost() + Master.getDuals_serveCustomersConstr().get(id) + (type.equals("OnDemand") ? this.reward:0); //Reduced cost
								newWeights[1] = weights[1] + arc.getCost(); //Cost
								newWeights[2] = weights[2] + arc.getTime(); //Time
								newWeights[3] = weights[3]; //Load
								newWeights[4] = weights[4]; //Waiting time
								newWeights[5] = weights[5]; //Walking distance
								newWeights[6] = 0; //Subtour time
								newWeights[7] = weights[7]; // Number of on-demand tasks served
								newWeights[8] = weights[8]; //# of walking subtours
								
							// Head of the arc
								
								int arcHead = arc.getHead().id;
								int arcType = arc.getT_mode();
								if(arcType == 2) {
									newWeights[5] += arc.getDistance();
									newWeights[6] += arc.getTime();
									newWeights[8] += 1;
								}
								
							// Check for feasibility:
								
								if((CG.isForbidden[id][arcHead][0] == 0 || arcType == 2)
										&& (CG.isForbidden[id][arcHead][1] == 0 || arcType == 1)
										&& newWeights[2] <= arc.getHead().tw_b
										
										&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
										&& newWeights[5] <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT
										) {
									
									//Adds this arc to the pathM:
									
									if(arc.getT_mode() == 1) {
										pathM.add("("+arc.getTail().id+"-"+arc.getHead().id+")");
									}
									else if(arc.getT_mode() == 2) {
										pathM.add("("+arc.getTail().id+"_"+arc.getHead().id+")");
									}
									
									// If the head of the arc is the final node, pulse the final node	
									
									if(arcHead == GraphManager.end_depot.id) {
										
										GraphManager.end_depot.pulseMT(newWeights,path,pathM,thread);
										
									}else {
										
										// Update cuts info
										
										for(Integer id_cut:arc.getHead().subsetRow_ids) {
											if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+thread)) {
												PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread)+1);
					
												if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread) == 2) {
													newWeights[0] = newWeights[0] - Master.getDuals_subset().get(id_cut);
												}
											}
										}
										
										// Pulse the head node:
										
										if(arcType == 1) {
											arc.getHead().pulseMT(newWeights,path,pathM,thread);
										}else {
											arc.getHead().pulseMT_parked(newWeights,path,pathM,thread,id);
											
										}
										
										// Update cuts info
										
										for(Integer id_cut:arc.getHead().subsetRow_ids) {
											if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+thread)) {
												PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread)-1);
					
												
											}
										}
										
									}
									
									pathM.remove(pathM.size()-1);
									
									
								}
								
						}
						
						// Remove the explored node from the path
						path.remove((path.size() - 1));
						
					}
	}
	
	
	// Pruning strategies:	
	
		/** Rollback pruning strategy
		 * @param path current partial path
		 * @param pCost current cost
		 * @param pTime current time
		 * @return
		 */
		private boolean rollback(ArrayList<Integer> path, ArrayList<String> pathM,double pCost, double pTime) {
			// Can't use the strategy for the start node
			if(path.size()<=2){
				return false;
			}
			else{
				// Calculate the cost for the rollback pruning strategy 
				int prevNode = (int) path.get(path.size()-1);
				int directNode = (int) path.get(path.size()-2);
				String prevStep = pathM.get(pathM.size()-1);
				String directStep = pathM.get(pathM.size()-2);
				
				double directCost = Double.POSITIVE_INFINITY;
				
				if(prevStep.split("-").length>1 && directStep.split("-").length>1) {
					
					Arc arc1 = GraphManager.arcs.get(prevNode+"-"+id);
					Arc arc2 = GraphManager.arcs.get(directNode+"-"+prevNode);
					Arc arc3 = GraphManager.arcs.get(directNode+"-"+id);
					
					if(CG.isForbidden[prevNode][id][0] == 0 && CG.isForbidden[directNode][prevNode][0] == 0 && CG.isForbidden[directNode][id][0] == 0) {
						
						try {
							directCost = pCost-arc1.getReduced_cost()-arc2.getReduced_cost()+arc3.getReduced_cost();
						}
						catch(Exception e) {
							System.out.println(prevStep+" - "+directStep+" - "+path.toString()+" - "+pathM.toString());
							System.out.println(GraphManager.visited[5]+" - "+GraphManager.visited[8]+" - "+GraphManager.visited[1]+" - "+GraphManager.visited[0]);
							System.exit(0);
						}
					}
					
					
					//double directTime = pTime-DataHandler.distance[prevNode][id]-DataHandler.cost[directNode][prevNode]+DataHandler.cost[directNode][id];
					
				}
				
				
				if(directCost<=pCost ){
					return true;
				}
			}
		
			return false;
		}
		
		/** Rollback pruning strategy
		 * @param path current partial path
		 * @param pCost current cost
		 * @param pTime current time
		 * @return
		 */
		private boolean rollback_parked(ArrayList<Integer> path, ArrayList<String> pathM,double pCost, double pTime,int parkSpot) {
			// Can't use the strategy for the start node
			if(path.size()<=2){
				return false;
			}
			else{
				// Calculate the cost for the rollback pruning strategy 
				int prevNode = (int) path.get(path.size()-1);
				int directNode = (int) path.get(path.size()-2);
				String prevStep = pathM.get(pathM.size()-1);
				String directStep = pathM.get(pathM.size()-2);
				
				double directCost = Double.POSITIVE_INFINITY;
				
				if(prevStep.split("_").length>1 && directStep.split("_").length>1) {
					
					if(directNode != id && prevNode != parkSpot) { //Is not a closed loop, nor two walks from the same stop (one long walk may break the time limit)
						Arc arc1 = GraphManager.arcs.get(prevNode+"_"+id);
						Arc arc2 = GraphManager.arcs.get(directNode+"_"+prevNode);
						Arc arc3 = GraphManager.arcs.get(directNode+"_"+id);
						
						if(arc1 != null && arc2 != null && arc3 != null) {
							
							if(CG.isForbidden[prevNode][id][1] == 0 && CG.isForbidden[directNode][prevNode][1] == 0 && CG.isForbidden[directNode][id][1] == 0) {
								
								if(id == parkSpot) {
									directCost = pCost+Master.getDuals_serveCustomersConstr().get(id)-arc1.getReduced_cost()-arc2.getReduced_cost()+arc3.getReduced_cost();
									
								}else {
									try {
										directCost = pCost-arc1.getReduced_cost()-arc2.getReduced_cost()+arc3.getReduced_cost();
									}catch(Exception e) {
										System.out.println(prevStep+" - "+directStep+" - "+prevNode+" - "+directNode+" - "+id);
										e.printStackTrace();
										System.exit(0);
									}
								}
							}
							
						}
						
						
					}
					
					
					//double directTime = pTime-DataHandler.distance[prevNode][id]-DataHandler.cost[directNode][prevNode]+DataHandler.cost[directNode][id];
					
				}
				
				
				if(directCost<=pCost ){
					return true;
				}
			}
		
			return false;
		}
		
		/** Rollback pruning strategy
		 * @param path current partial path
		 * @param pCost current cost
		 * @param pTime current time
		 * @return
		 */
		private boolean rollback_driving(ArrayList<Integer> path, double pCost, double pTime) {
			// Can't use the strategy for the start node
			if(path.size()<=2){
				return false;
			}
			else{
				// Calculate the cost for the rollback pruning strategy 
				int prevNode = (int) path.get(path.size()-1);
				int directNode = (int) path.get(path.size()-2);
				
				Arc arc1 = GraphManager.arcs.get(prevNode+"-"+id);
				Arc arc2 = GraphManager.arcs.get(directNode+"-"+prevNode);
				Arc arc3 = GraphManager.arcs.get(directNode+"-"+id);
				double directCost = Double.POSITIVE_INFINITY;
				
				if(CG.isForbidden[prevNode][id][0] == 0 && CG.isForbidden[directNode][prevNode][0] == 0 && CG.isForbidden[directNode][id][0] == 0) {
					
					try {
						directCost = pCost-arc1.getReduced_cost()-arc2.getReduced_cost()+arc3.getReduced_cost();
					}catch(Exception e) {
						e.printStackTrace();
						System.out.println("Problem doing rollback: "+path.toString()+" - "+prevNode+" - "+directNode+" - "+id);
						System.exit(0);
					}
				}
				
				//double directTime = pTime-DataHandler.distance[prevNode][id]-DataHandler.cost[directNode][prevNode]+DataHandler.cost[directNode][id];
				
				
				if(directCost<=pCost ){
					return true;
				}
			}
		
			return false;
		}
	
	// Auxiliary methods:
	
	public String toCompleteString() {
		return "Customer: "+id+" located at: ("+coor_x+";"+coor_y+")"+" may be visited by: ("+tw_a+";"+tw_b+")";
	}
	
	/**
	 * @return the subsetRow_ids
	 */
	public ArrayList<Integer> getSubsetRow_ids() {
		return subsetRow_ids;
	}

	/**
	 * @param subsetRow_ids the subsetRow_ids to set
	 */
	public void setSubsetRow_ids(ArrayList<Integer> subsetRow_ids) {
		this.subsetRow_ids = subsetRow_ids;
	}
}
