package dataStructures;

import java.util.ArrayList;

import columnGeneration.Master;
import columnGeneration.CG;
import parameters.GlobalParameters;
import pricingProblem.PricingProblem_Handler;

public class StartDepot extends Node{

	
	/**
	 * This method creates a new source depot node
	 * @param i id
	 * @param x x coordinate
	 * @param y y coordinate
	 * @param e early arrival time
	 * @param l late arrival time
	 */
	public StartDepot(int i, double x, double y, double e,double l) {
		
		id = i;
		coor_x = x;
		coor_y = y;
		tw_a = e;
		tw_b = l;
		subsetRow_ids = new ArrayList<Integer>();
		type = "Depot";
		
		// Arcs:
		
		forwardStar = new ArrayList<Arc>();
		forwardStar_drive = new ArrayList<Arc>();
		forwardStar_walk = new ArrayList<Arc>();
		firstTime_drive = true;
		firstTime_walk = true;
		firstTime = true;
	
	}
	
	public String toCompleteString() {
		return "SourceDepot: "+id+" located at: ("+coor_x+";"+coor_y+")"+" may be visited by: ("+tw_a+";"+tw_b+")";
	}

	
	
	@Override
	protected void pulseBound_driving(double[] weights, ArrayList<Integer> path,
			ArrayList<String> pathM, int root) {
		
		// Empty: we never run this method for this type of node.
		
	}

	@Override
	protected void pulseBound(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM,
			int root) {
		
		// Empty: we never run this method for this type of node.
		
	}

	@Override
	protected void pulseBound_parked(double[] weights, ArrayList<Integer> path,
			ArrayList<String> pathM, int root, int park) {
		
		// Empty: we never run this method for this type of node.
		
	}

	@Override
	protected void pulseBound_unparked(double[] weights, ArrayList<Integer> path,
			ArrayList<String> pathM, int root) {
		
		// Empty: we never run this method for this type of node.
		
	}

	
	@Override
	public void pulseMT_driving(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM,
			int thread) throws InterruptedException {
		
		
		//System.out.println("PMTDepot: "+path.toString()+" - "+GraphManager.PrimalBound+" - "+weights[0]+" - "+weights[2]);
		
		// Check if we can stop the pulse heuristically:
		
			if(PricingProblem_Handler.getPruneHarder() == 0 && (System.nanoTime()-PricingProblem_Handler.getITime())/1000000000 > GlobalParameters.TIME_LIMIT_PULSE_SEC){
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
							newWeights[2] = weights[2] + arc.getTime(); //Time
							newWeights[3] = weights[3]; //Load
							newWeights[4] = weights[4]; //Waiting time
							newWeights[5] = weights[5]; //Walking distance
							newWeights[6] = weights[6]; //Subtour time
							newWeights[7] = weights[7]; // Number of on-demand tasks served
							
						// Head of the arc
							
							int arcHead = arc.getHead().id;
							
						// Check for feasibility:
							
							if(CG.isForbidden[id][arcHead][0] == 0
									&& newWeights[2] <= arc.getHead().tw_b
									&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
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
									
									// If standing in the start node, wait for the next available thread to trigger the exploration
									
									boolean stopLooking = false;
									for (int j = 1; j < GlobalParameters.PULSE_NUM_THREADS+1; j++) {
										if(!DataHandler.threads[j].isAlive()){
											DataHandler.threads[j] = new Thread(new PulseDrivingTask(arc.getHead(),newWeights, path, pathM,j));
											DataHandler.threads[j].start();
											stopLooking = true;
											j = 1000;
										}
									}
									if (!stopLooking) {
										DataHandler.threads[1].join();
										DataHandler.threads[1] = new Thread(new PulseDrivingTask(arc.getHead(),newWeights, path, pathM,1));
										DataHandler.threads[1].start();
									}
									
			
									// Update cuts info
									
									for(Integer id_cut:arc.getHead().subsetRow_ids) {
										if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+thread)) {
											
											PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+thread)-1);
										}
									}
									
								}
								
								
								
							}
						
				}
				// Wait for all active threads to finish	
				
				for (int k = 1; k < GlobalParameters.PULSE_NUM_THREADS+1; k++) {
					DataHandler.threads[k].join();
				}
				
				// Remove the explored node from the path
				path.remove((path.size() - 1));
				GraphManager.visitedMT[id][thread] = 0;
				
			}
					
	}
	
	@Override
	public void pulseMT(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM,
			int thread) throws InterruptedException {
		
		// Check if we can stop the pulse heuristically:
		
					if(PricingProblem_Handler.getPruneHarder() == 0 && (System.nanoTime()-PricingProblem_Handler.getITime())/1000000000 > GlobalParameters.TIME_LIMIT_PULSE_SEC){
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
							) {
					
						// If the pulse is not pruned add it to the path
						
							GraphManager.visitedMT[id][thread]=1;
							path.add(id);	
					
						// Evaluate all the outgoing driving arcs:
						
							for(Arc arc : this.forwardStar_drive) {
								
								// Update the weights:
								
									double[] newWeights = new double[9];
									newWeights[0] = weights[0] + arc.getReduced_cost(); //Reduced cost
									newWeights[1] = weights[1] + arc.getCost(); //Cost
									newWeights[2] = weights[2] + arc.getTime(); //Time
									newWeights[3] = weights[3]; //Load
									newWeights[4] = weights[4]; //Waiting time
									newWeights[5] = weights[5]; //Walking distance
									newWeights[6] = weights[6]; //Subtour time
									newWeights[7] = weights[7]; // Number of on-demand tasks served
									newWeights[8] = weights[8]; // Number of subtours done
									
								// Head of the arc
									
									int arcHead = arc.getHead().id;
									
								// Check for feasibility:
									
									if(CG.isForbidden[id][arcHead][0] == 0
											&& newWeights[2] <= arc.getHead().tw_b
											&& newWeights[2] <= GlobalParameters.ROUTE_DURATION_LIMIT
											) {
										
										//Adds this arc to the pathM:
										
										if(arc.getT_mode() == 1) {
											pathM.add("("+GraphManager.end_depot.id+"-"+arc.getHead().id+")");
										}
										else if(arc.getT_mode() == 2) {
											pathM.add("("+GraphManager.end_depot.id+"_"+arc.getHead().id+")");
										}
										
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
											
											// If standing in the start node, wait for the next available thread to trigger the exploration
											
											boolean stopLooking = false;
											for (int j = 1; j < GlobalParameters.PULSE_NUM_THREADS+1; j++) {
												if(!DataHandler.threads[j].isAlive()){
													DataHandler.threads[j] = new Thread(new PulseWithLoopsTask(arc.getHead(),newWeights, path, pathM,j,arc.getT_mode()));
													DataHandler.threads[j].start();
													stopLooking = true;
													j = 1000;
												}
											}
											if (!stopLooking) {
												DataHandler.threads[1].join();
												DataHandler.threads[1] = new Thread(new PulseWithLoopsTask(arc.getHead(),newWeights, path, pathM,1,arc.getT_mode()));
												DataHandler.threads[1].start();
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
						// Wait for all active threads to finish	
						
						for (int k = 1; k < GlobalParameters.PULSE_NUM_THREADS+1; k++) {
							DataHandler.threads[k].join();
						}
						
						// Remove the explored node from the path
						path.remove((path.size() - 1));
						GraphManager.visitedMT[id][thread] = 0;
						
					}
	}

	@Override
	protected void pulseMT_parked(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM,
			int thread, int park) throws InterruptedException {
		
		
	}

	@Override
	protected void pulseMT_unparked(double[] weights, ArrayList<Integer> path,
			ArrayList<String> pathM, int thread) throws InterruptedException {
		
	}
	
}

