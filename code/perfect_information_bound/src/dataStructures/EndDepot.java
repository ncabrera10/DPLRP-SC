package dataStructures;

import java.util.ArrayList;
import java.util.Hashtable;

import columnGeneration.Master;
import parameters.GlobalParameters;
import pricingProblem.PricingProblem_Handler;

public class EndDepot extends Node{

	/**
	 * Best solution found at any time of the exploration
	 */
	public ArrayList<Integer> Path;

	/**
	 * Best solution time
	 */
	public double PathTime;
	
	/**
	 * Best solution time
	 */
	public double PathWaitingTime;
	
	/**
	 * Best solution reduced cost
	 */
	public double PathReducedCost;
	
	/**
	 * Best solution cost
	 */
	public double PathCost;	
	
	/**
	 * Best solution walking distance
	 */
	public double PathWalkingDistance;	
		
	// The current pool of paths found 
	
	public Hashtable<Integer, Double> routesPoolC;
	public Hashtable<Integer, Double> routesPoolRC;
	public Hashtable<Integer, Double> routesPoolTime;
	public Hashtable<Integer, Double> routesPoolWaitingTime;
	public Hashtable<Integer, Double> routesPoolWalkingDist;
	public Hashtable<Integer, Double> routesPoolNumOnDemand;
	public Hashtable<Integer, Integer> routesNumWalkLoops;
	public Hashtable<Integer, ArrayList<Integer>> routesPoolCustomers;
	public ArrayList<String> pool;
	public ArrayList<String> poolPath;
	public ArrayList<String> poolProfile;
	
	/**
	 * This method creates a new end depot node
	 * @param i id
	 * @param x x coordinate
	 * @param y y coordinate
	 * @param e early arrival time
	 * @param l late arrival time
	 */
	public EndDepot(int i,int or_i, double x, double y, double e,double l) {
		
		id = i;
		original_id = or_i;
		coor_x = x;
		coor_y = y;
		tw_a = e;
		tw_b = l;
		type = "Depot";
		
		Path= new ArrayList<Integer>();
		pool = new ArrayList<String>();
		poolPath = new ArrayList<String>();
		poolProfile = new ArrayList<String>();
		routesPoolC = new Hashtable<Integer, Double>();
		routesPoolRC  = new Hashtable<Integer, Double>();
		routesPoolTime = new Hashtable<Integer, Double>();
		routesPoolNumOnDemand = new Hashtable<Integer, Double>();
		
		routesPoolWaitingTime = new Hashtable<Integer, Double>();
		routesPoolWalkingDist = new Hashtable<Integer, Double>();
		routesPoolCustomers = new Hashtable<Integer,ArrayList<Integer>>();
		routesNumWalkLoops = new Hashtable<Integer,Integer>();
	}
	
	/**
	 * This method resets the current pool
	 */
	public void reset() {
		pool = new ArrayList<String>();
		poolPath = new ArrayList<String>();
		routesPoolC = new Hashtable<Integer, Double>();
		routesPoolRC  = new Hashtable<Integer, Double>();
		routesPoolNumOnDemand = new Hashtable<Integer, Double>();
		routesPoolWaitingTime = new Hashtable<Integer, Double>();
		routesPoolWalkingDist = new Hashtable<Integer, Double>();
		routesPoolCustomers = new Hashtable<Integer,ArrayList<Integer>>();
		routesNumWalkLoops = new Hashtable<Integer,Integer>();
	}
	
	public String toString() {
		return "EndDepot: "+id+" located at: ("+coor_x+";"+coor_y+")"+" may be visited by: ("+tw_a+";"+tw_b+")";
	}

	@Override
	protected void pulseBound_driving(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int root) {
		
		//System.out.println("PMTD: "+path.toString()+" - "+GraphManager.PrimalBound+" - "+weights[0]+" - "+weights[2]+" - "+root+" - "+GraphManager.PrimalBound);
		
		// If the path is feasible update values for the bounding matrix and primal bound
		
			if ((weights[2]) <= GlobalParameters.ROUTE_DURATION_LIMIT) {
	
				if ((weights[0]) < GraphManager.bestCost[root]) {
					GraphManager.bestCost[root] = (weights[0]);
					
					if (weights[0] < GraphManager.PrimalBound) {
						
						GraphManager.PrimalBound = weights[0];
	
					}
					
				}
			
			}
	}

	@Override
	protected void pulseMT_driving(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int thread)
			throws InterruptedException {
		
		
		// If the path is feasible and better than the best known solution update the best known solution and primal bound	
		
					if ((weights[2]) <= GlobalParameters.ROUTE_DURATION_LIMIT) {
							
							if (weights[0] < GraphManager.PrimalBound - Math.pow(10,-GlobalParameters.PRECISION) && path.size() > 1) {
								
								
								GraphManager.PrimalBound = weights[0];
								this.PathReducedCost =  weights[0];
								this.PathCost = weights[1];
								this.PathTime = weights[2];
								this.PathWaitingTime = weights[4];
								this.PathWalkingDistance =  weights[5];
								
								this.Path.clear();
								this.Path.add(id);
			
								for (int i = 1; i < path.size(); i++) {
									this.Path.add(path.get(i));
									
								}
								this.Path.add(id);
								
								String route = "";
								for(int i = 1; i < this.Path.size()-1; i++) {
									route += "("+this.Path.get(i-1)+"-"+this.Path.get(i)+");";
								}
								route += "("+this.Path.get(this.Path.size()-2)+"-"+this.Path.get(this.Path.size()-1)+")";
								
								String workers = "";
								
								
								if(weights[0] < Master.getDuals_maximumWorkConstr() - Math.pow(10,-GlobalParameters.PRECISION)) {
									
									String keyS = workers+"|"+this.Path.toString();
									int id_path = PricingProblem_Handler.getNumPaths();
									
										routesPoolRC.put(id_path,weights[0]-Master.getDuals_maximumWorkConstr());
										routesPoolC.put(id_path,weights[1]);
										routesPoolTime.put(id_path,weights[2]);
										routesPoolWaitingTime.put(id_path,weights[4]);
										routesPoolWalkingDist.put(id_path,weights[5]);
										routesPoolNumOnDemand.put(id_path,-1*weights[7]);
										routesNumWalkLoops.put(id_path, 0);
										pool.add(keyS);
										poolPath.add(route);
										poolProfile.add(workers);
										PricingProblem_Handler.setPruneHarder(0);
										PricingProblem_Handler.setPrimalBound(weights[0]);
										PricingProblem_Handler.setNumPaths(PricingProblem_Handler.getNumPaths()+1);
										if(PricingProblem_Handler.getNumPaths() > GlobalParameters.MAX_PATHS_PER_ITERATION) {
											PricingProblem_Handler.setStop(true);
										}
										
										
									
									
								}
								
								
							}
					
			
						}
					
	}

	@Override
	protected void pulseBound(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int root) {
		// If the path is feasible update values for the bounding matrix and primal bound
		
		//System.out.println(path.toString()+" - "+pathM.toString()+" - "+root+" - "+weights[0]+" - "+GraphManager.PrimalBound);
				if ((weights[2]) <= GlobalParameters.ROUTE_DURATION_LIMIT && weights[5] <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT) {
			
					if ((weights[0]) < GraphManager.bestCost[root] - Math.pow(10,-GlobalParameters.PRECISION)) {
						GraphManager.bestCost[root] = (weights[0]);
						
						if (weights[0] < GraphManager.PrimalBound - Math.pow(10,-GlobalParameters.PRECISION)) {
							
							GraphManager.PrimalBound = weights[0];
			
						}
						
					}
				
				}
				
	}

	@Override
	protected void pulseBound_parked(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int root,
			int park) {
		// TODO Auto-generated method stub
		
	}

	@Override
	protected void pulseBound_unparked(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int root) {
		// TODO Auto-generated method stub
		
	}

	@Override
	protected void pulseMT(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int thread)
			throws InterruptedException {
		// If the path is feasible and better than the best known solution update the best known solution and primal bound	
		
					if ((weights[2]) <= GlobalParameters.ROUTE_DURATION_LIMIT && weights[5] <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT) {
							
							if (weights[0] < GraphManager.PrimalBound - Math.pow(10,-GlobalParameters.PRECISION) && path.size() > 1) {
								
								GraphManager.PrimalBound = weights[0];
								this.PathReducedCost =  weights[0];
								this.PathCost = weights[1];
								this.PathTime = weights[2];
								this.PathWaitingTime = weights[4];
								this.PathWalkingDistance =  weights[5];
								
								this.Path.clear();
								this.Path.add(id);
			
								for (int i = 1; i < path.size(); i++) {
									this.Path.add(path.get(i));
									
								}
								this.Path.add(id);
								
								String route = "";
								for(int i = 0; i < pathM.size()-1; i++) {
									route += pathM.get(i)+";";
								}
								route += pathM.get(pathM.size()-1);
								
								String workers = "";
								
								if(weights[0] < Master.getDuals_maximumWorkConstr() - Math.pow(10,-GlobalParameters.PRECISION)) {
									//System.out.println(workers+"|"+Path.toString()+" - "+weights[0]+" - "+weights[1]);
									String keyS = workers+"|"+this.Path.toString();
									int id_path = PricingProblem_Handler.getNumPaths();
									
									
										routesPoolRC.put(id_path,weights[0]-Master.getDuals_maximumWorkConstr());
										routesPoolC.put(id_path,weights[1]);
										routesPoolTime.put(id_path,weights[2]);
										routesPoolWaitingTime.put(id_path,weights[4]);
										routesPoolWalkingDist.put(id_path,weights[5]);
										routesPoolNumOnDemand.put(id_path,-1* weights[7]);
										routesNumWalkLoops.put(id_path, (int) weights[8]);
										pool.add(keyS);
										poolPath.add(route);
										poolProfile.add(workers);
										PricingProblem_Handler.setPruneHarder(0);
										PricingProblem_Handler.setPrimalBound(weights[0]);
										PricingProblem_Handler.setNumPaths(PricingProblem_Handler.getNumPaths()+1);
										if(PricingProblem_Handler.getNumPaths() > GlobalParameters.MAX_PATHS_PER_ITERATION) {
											PricingProblem_Handler.setStop(true);
										}
									
									
									
								}
								
								
								
							}
					
			
						}

	}

	@Override
	protected void pulseMT_parked(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int thread,
			int park) throws InterruptedException {
		// TODO Auto-generated method stub
		
	}

	@Override
	protected void pulseMT_unparked(double[] weights, ArrayList<Integer> path, ArrayList<String> pathM, int thread)
			throws InterruptedException {
		// TODO Auto-generated method stub
		
	}
}
