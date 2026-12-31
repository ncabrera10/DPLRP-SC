package split;

import java.util.ArrayList;
import java.util.HashMap;

import core.DistanceMatrix;
import core.JVRAEnv;
import core.Route;
import core.RouteAttribute;
import core.Solution;
import core.Split;
import core.TSPSolution;
import core.VRPSolution;
import parameters.GlobalParameters;
import pulseStructures.PulseHandler;
import pulseStructures.PulseNode;

/**
 * Implements the split procedure as described in Cabrera et al. (2022).
 * 
 */
public class SplitConditional implements Split{

	/**
	 * The distance matrix
	 */
	private final DistanceMatrix driving_distances;
	
	/**
	 * The walking distances matrix
	 */
	private final DistanceMatrix walking_distances;
	
	/**
	 * The driving times matrix
	 */
	private final DistanceMatrix driving_times;
	
	
	/**
	 * The walking times matrix
	 */
	private final DistanceMatrix walking_times;
	
	/**
	 * Time limit for the route (considering what the worker already did!)
	 */
	private final double route_duration_limit;
	
	/**
	 * Time available for walking
	 */
	private final double route_walkdist_limit;
	
	/**
	 * The service times for each node
	 */
	private final ArrayList<Double> service_times;
	
	/**
	 * The id's of the nodes that have not been served
	 */
	private final ArrayList<Integer> not_served_ids;
	
	/**
	 * The id of the worker associated with this split
	 */
	
	private final int id_worker;
	
	/**
	 * The starting id of the node that is the root of the route
	 */
	
	private final int start_location;
	
	/**
	 * The id of the first on-demand task.
	 */
	private final int min_id_ondemand;
	
	/**
	 * This method creates a new instance of the HpMP split algorithm
	 * @param distances
	 * @param m
	 * @param M
	 */
	public SplitConditional(DistanceMatrix driving_distances, DistanceMatrix d_times,DistanceMatrix walking_distances, DistanceMatrix w_times,double time_limit,double walkd_limit,ArrayList<Double> serv_times, ArrayList<Integer> ids, int worker_id, int start, int cutoff) {
		this.driving_distances = driving_distances;
		this.walking_distances = walking_distances;
		this.driving_times = d_times;
		this.walking_times = w_times;
		this.route_duration_limit = time_limit;
		this.route_walkdist_limit = walkd_limit;
		this.service_times = serv_times;
		this.not_served_ids = ids;
		this.id_worker = worker_id;
		this.start_location = start;
		this.min_id_ondemand = cutoff;
	}
	
	@Override
	public Solution split(TSPSolution r){	
		
		// Remove the first and last node of the tsp (the depot)
		
		r.remove(0);
		r.remove(r.size()-1);
		
		// Number of nodes:
		
		int N = r.size()+1;
		
		// Initializes a set of hashmaps to store information about the routes built:
		
		HashMap<String,String> routeStrings = new HashMap<String,String>();
		HashMap<String,Double> routeTimes = new HashMap<String,Double>();
		HashMap<String,Double> routeCosts = new HashMap<String,Double>();
		HashMap<String,Double> routeDists = new HashMap<String,Double>();
		
		//Initialize labels for the shortest path:
		
		int[] P = new int[N];			//The predecesor labels
		double[] V=new double[N];		//The shortest path labels: Cost
		double[] T=new double[N];		//The shortest path labels: Total time
		for(int i=1;i<N;i++){
			V[i]=Double.MAX_VALUE;
			T[i]=Double.MAX_VALUE;
		}
		
		//1. First loop: All split nodes
		
		for(int i=0;i<N-1;i++){ 	//(Tail)
			
			//Check a route where only the current node is visited:
			
			
				int j = i+1; 		//(Head)
				double[] weights = new double[2];
				weights[0] = (driving_distances.getDistance(0, r.get(j-1)) + driving_distances.getDistance(r.get(j-1),0)) * GlobalParameters.VARIABLE_COST; 
				weights[1] = (driving_times.getDistance(0, r.get(j-1)) + driving_times.getDistance(r.get(j-1),0)) + service_times.get(r.get(j-1)) + GlobalParameters.PARKING_TIME_MIN; //time
			
				double label = GlobalParameters.FIXED_COST + V[i];
				weights[0] = weights[1];
				label += weights[0];
				if(label < V[j]){
					if(weights[1] <= this.route_duration_limit) {
						V[j] = label;
						P[j] = i;
						//Add's the route:
						routeStrings.put((i+";"+j),"CD -> "+not_served_ids.get(r.get(j-1))+" || "+not_served_ids.get(r.get(j-1))+" -> "+"CD");
						routeTimes.put((i+";"+j),weights[1]);
						routeCosts.put((i+";"+j),weights[0]+GlobalParameters.FIXED_COST);
						routeDists.put((i+";"+j),0.0);
						
					}
				}
			
				
			//The first head:
			
				j = i+2; 		//(Head)
			
			//Creates a pulse handler (an empty board for the pulse):
			
				PulseHandler pH = new PulseHandler(driving_distances,driving_times,walking_distances,walking_times,r,true);
				
			// A counter to know if the network must be created from scratch or not:
				
				int cont = 1;
				boolean stopLoop = false; // Should we continue building arcs using this tail node?
				
			//2. Second loop: all possible head nodes:
				
			    r.insert(0,i); //Inserts the depot into the tsp tour position
			    
			    while(!stopLoop && j<N){
					
			    	   
						stopLoop = true;	
						
						double[] newWeights = new double[3];
						
						if(cont == 1) {
							
							newWeights = calculateDRWW(i, j+1,pH,r);
							cont++;
							
							
						}else {
							newWeights = calculateDRWWRep(i, j+1,pH,r);
							
						}
				
						
						////We check if the pulse was able to build a solution:
						
						if(newWeights[1] < Double.POSITIVE_INFINITY){
							
							//We must continue:
							
							stopLoop = false;
							
							// Check if we should update the shortest path labels:
							
							if(newWeights[0]+ V[i] < V[j]) { 
								
								//Adds the route:
								
								routeStrings.put((i+";"+j),recoverRoute(pH.getPath(),r,(i+";"+j)));
								routeTimes.put((i+";"+j),newWeights[1]);
								routeCosts.put((i+";"+j),newWeights[0]);
								routeDists.put((i+";"+j),newWeights[2]);
								
							//Updates labels:
							
								V[j] = newWeights[0]+ V[i];
								P[j] = i;	
								 
							}
							
						}
						
						//Update j
						j+=1;
						
				}
			   
				r.remove(i);
				
			
		}
		
		return extractRoutes(P,V,T, r,N,routeStrings,routeTimes,routeCosts,routeDists);
	}
	

	/**
	 * Extracts the routes from the labels, builds a solution, and evaluates the solution
	 * @param P the predecessors
	 * @param V the shortest path labels
	 * @param tsp the TSP tour
	 * @return a solution with the routes in the optimal partition of the TSP tour
	 */
	private VRPSolution extractRoutes(int[] P, double[] V, double[]T, TSPSolution tsp, int N, HashMap<String,String> routeStrings,HashMap<String,Double> routeTimes,HashMap<String,Double> routeCosts,HashMap<String,Double> routeDists){
		
		VRPSolution s = new VRPSolution();
		double of = 0;
		int head = N-1;
		while(head!=0){
			int tail = P[head]; //The tail of the arc representing the route being currently built
			
			// Create the new route
			
			Route r=JVRAEnv.getRouteFactory().buildRoute();
			r.add(0);
			int reward = 0;
			double service_time = 0;
			for(int i = tail; i < head; i++) {
				int node = tsp.get(i);
				service_time += service_times.get(node);
				r.add(not_served_ids.get(node));
				if(not_served_ids.get(node) >= this.min_id_ondemand) {
					reward++;
				}
			}
			
			
			if(routeCosts.containsKey(tail+";"+head)) {
				
				r.add(0);
				String chain = routeStrings.get(tail+";"+head);
				
				chain = chain.replace(" -> 0 ->", (" -> "+start_location+" ->"));
				chain = chain.replace(" -> 0 ---", (" -> "+start_location+" ---"));
				chain = chain.replace(" --- 0 ->", (" --- "+start_location+" ->"));
				chain = chain.replace(" --- 0 ||", (" --- "+start_location+" ||"));
				chain = chain.replace("|| 0 --- ", ("|| "+start_location+" --- "));
				chain = chain.replace("|| 0 -> ", ("|| "+start_location+" -> "));
				
				if(start_location != 0) {
					chain = chain.replace("CD -> ", start_location+" -> ");	
				}
				
				r.setAttribute(RouteAttribute.SERVICE_TIME, service_time);
				r.setAttribute(RouteAttribute.COST, routeCosts.get(tail+";"+head)-GlobalParameters.FIXED_COST);
				r.setAttribute(RouteAttribute.DURATION, routeTimes.get(tail+";"+head)+GlobalParameters.ROUTE_DURATION_LIMIT-route_duration_limit);
				r.setAttribute(RouteAttribute.CHAIN, chain);
				r.setAttribute(RouteAttribute.WORKER_ID, id_worker);
				r.setAttribute(RouteAttribute.START_NODE,start_location);
				r.setAttribute(RouteAttribute.REWARD, reward);
				r.setAttribute(RouteAttribute.START_TIME, GlobalParameters.ROUTE_DURATION_LIMIT-route_duration_limit);
				r.setAttribute(RouteAttribute.START_WALK_DISTANCE, GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-route_walkdist_limit);
				r.setAttribute(RouteAttribute.IS_BACK_TRIP,false);
				r.setAttribute(RouteAttribute.CREATED_BY,"SplitConditional");
				r.setAttribute(RouteAttribute.DISTANCE, routeDists.get(tail+";"+head) +  GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-route_walkdist_limit);
				r.setAttribute(RouteAttribute.POTENTIAL, 0.0);
				
				// Add the route to the solution
				
				s.addRoute(r);
				of+=routeCosts.get(tail+";"+head);
			}
			
			head = P[head];
			
			
		}
	
		// Sets the objective function
		
		s.setOF(of);
		return s;
	}
	
	/**
	 * This method creates the auxiliary graph for the pulse algorithm and runs the pulse
	 * @param i tail node on the split graph
	 * @param j head node on the split graph
	 * @param pH board for the pulse
	 * @return the weights of the minimum cost path that satisfies the time constraint
	 */
	public double[] calculateDRWW(int i,int j,PulseHandler pH,TSPSolution tspTour) {
		
		//Creates the weights
			
			double[] newWeights = new double[3];
	
		//Create nodes:
			
			for(int l=i+1;l<=j;l++) { //rows
				for(int m=i+1;m<=j;m++) { //columns
					if(l<=m) {
						pH.addNode(l+","+m);
					}
				}
			}
				
		//Modifies the labels of the initial node (Where the shortest path begins)
			
			pH.getNodes().get((i+1)+","+(i+1)).setLabelsCD(0,0); //We set the first move from the CD !!!!!
			
		//Create arcs: (Note that we do it like on the bellman ford procedure !! (Going by layers)
		
			developFirst(i+1,i+1,j,i+1,pH,tspTour);
			
			
			for(int m=i+2;m<j;m++) { //columns
				for(int l=i+1;l<=j;l++) { //rows
					if(l<=m) {
						develop(l,m,j,i+1,pH,tspTour);
					}
				}
			}
		
			
		//This method runs the pulse algorithm
		
			
			pH.runPulse(i,j,this.route_duration_limit,this.route_walkdist_limit,((i+1)+","+(i+1)),1);
			
			
		//Saves the solution of the pulse
			
			newWeights[0] = pH.getPrimalBound()+GlobalParameters.FIXED_COST;
			newWeights[1] = pH.getTimeStar();
			newWeights[2] = pH.getDistStar();
			
		return newWeights;
	}
	
	/**
	 * This method creates the auxiliary graph for the pulse algorithm and runs the pulse.
	 * However, it only adds a layer of nodes !! Not all of them..
	 * @param i tail node on the split graph
	 * @param j head node on the split graph
	 * @param pH board for the pulse
	 * @return the weights of the minimum cost path that satisfies the time constraint
	 */
	public double[] calculateDRWWRep(int i,int j,PulseHandler pH,TSPSolution tspTour) {
		
		//Creates the weights
		
		double[] newWeights = new double[3];
	
	//Create only nodes that are new !
			
		for(int l=i+1;l<=j;l++) {
			for(int m=j;m<=j;m++) {
				pH.addNode(l+","+m);
			}
		}	
	
	//Modifies the labels of the initial node (Where the shortest path begins) (Maybe this is not needed..)
		
		pH.getNodes().get((i+1)+","+(i+1)).setLabelsCD(0,0); //We set the first move from the CD !!!!!
		
	//Create new arcs:
		
		developFirst2(i+1,i+1,j,i+1,pH,tspTour);
		
		for(int m=i+2;m<j;m++) {
			for(int l=i+1;l<j;l++) {
				if(l<=m) {
					develop2(l,m,j,i+1,pH,tspTour);
				}
			}
		}
	
	//This method runs the pulse algorithm
		
		pH.runPulse(i,j,this.route_duration_limit,this.route_walkdist_limit,((i+1)+","+(i+1)),1);
		
	//Saves the solution of the pulse
			
		newWeights[0] = pH.getPrimalBound()+GlobalParameters.FIXED_COST;
		newWeights[1] = pH.getTimeStar();	
		newWeights[2] = pH.getDistStar();
		

		return newWeights;
	}

	
	/**
	 * This method creates the arcs for the pulse board
	 * @param l vertical coordinate - parking spot
	 * @param m horizontal coordinate - client
	 * @param last maximum horizontal coordinate
	 * @param beg initial vertical coordinate
	 */
	public void developFirst(int l,int m,int last,int beg,PulseHandler pH,TSPSolution tspTour){
		
		//Initialize:

			double walkTime = 0;
			double walkDist = 0;
			double servTime = 0;
			
			servTime+=service_times.get(tspTour.get(m-1));
			
			int w = tspTour.get(m); //Client!
			int u = w;
			
		//Main loop:
				
			for(int j = m+1;j<=last;j++) {
				int v = tspTour.get(j-1); //Client!
				walkTime+=walking_times.getDistance(u, v);	//Going forward (between clients)
				walkDist+=walking_distances.getDistance(u, v);	//Going forward (between clients)
				servTime+=service_times.get(v);
				
				u = v;
					for(int p = beg;p<=last;p++) {
						if(p<=j) {
							
							//Update locations:

								int L = tspTour.get(p-1); //Parking spot!
								
								int k2 = tspTour.get(l-1); //Parking spot!	

							//Update walking time
								double walkDistA = walkDist+walking_distances.getDistance(L, w)+walking_distances.getDistance(v, L); 	//Movimiento de ps2 a un cliente + De vuelta desde el last client al ps2
								
								double walkTimeA = walkTime+walking_times.getDistance(L, w)+walking_times.getDistance(v, L); 	//Movimiento de ps2 a un cliente + De vuelta desde el last client al ps2
								
							//Check if we must add the arc:
								
							if(SubtourLimit.isRespected(tspTour, service_times, l, m, p, walkTimeA, servTime) && walkDistA <= route_walkdist_limit) {
								
								//Parking time:
								
									double parkTime = 0;
									if(l != p) {
										parkTime = GlobalParameters.PARKING_TIME_MIN;
									}
		
								//Driving time and distances	
								
									double divTimeA = driving_times.getDistance(k2, L); //Ir del ps1 al ps2
									double divDisA = driving_distances.getDistance(k2, L); //Ir del ps1 al ps2
									
									
									
								//Update total time
								
									double totTimeA = walkTimeA+divTimeA+parkTime+servTime;
								
									if(p >= l) {
										pH.addArc(l+","+m,p+","+j,arcCost(divDisA,totTimeA),totTimeA,walkDistA);
										
										PulseNode nodeI = pH.getNodes().get(l+","+m);
										PulseNode nodeF = pH.getNodes().get(p+","+j);
									
										if(totTimeA + nodeI.getMinTime()[1] < nodeF.getMinTime()[1]) {
											nodeF.getMinTime()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinTime()[0];
											nodeF.getMinTime()[1] = totTimeA + nodeI.getMinTime()[1];
											nodeF.getMinTime()[2] = walkDistA + nodeI.getMinTime()[2];
										}
										if(arcCost(divDisA,totTimeA) + nodeI.getMinCost()[0] < nodeF.getMinCost()[0]) {
											nodeF.getMinCost()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinCost()[0];
											nodeF.getMinCost()[1] = totTimeA + nodeI.getMinCost()[1];
											nodeF.getMinCost()[2] = walkDistA + nodeI.getMinCost()[2];
										}
										
										if(walkDistA + nodeI.getMinDist()[2] < nodeF.getMinDist()[2]) {
											nodeF.getMinDist()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinDist()[0];
											nodeF.getMinDist()[1] = totTimeA + nodeI.getMinDist()[1];
											nodeF.getMinDist()[2] = walkDistA + nodeI.getMinDist()[2];
										}
									}
									
								
							}
						}
					}
			}
	}
	
	
	
	/**
	 * This method creates the arc for the pulse board
	 * @param l vertical coordinate - parking spot
	 * @param m horizontal coordinate - client
	 * @param last maximum horizontal coordinate
	 * @param beg initial vertical coordinate
	 */
	public void develop(int l,int m,int last,int beg,PulseHandler pH,TSPSolution tspTour){
		
		//Initialize:

			double walkTime = 0;
			double walkDist = 0;
			double servTime = 0;
			
			int w = tspTour.get(m); //Client!
			int u = w;
			
		//Main loop:
				
			for(int j = m+1;j<=last;j++) {
				int v = tspTour.get(j-1); //Client!
				walkTime+=walking_times.getDistance(u, v);	//Going forward (between clients)
				walkDist+=walking_distances.getDistance(u, v);	//Going forward (between clients)
				servTime+=service_times.get(v);
				u = v;
					for(int p = beg;p<=last;p++) {
						if(p<=j) {
							
							//Update locations:

								int L = tspTour.get(p-1); 	//Parking spot!
								
								int k2 = tspTour.get(l-1); //Parking spot!	

							//Update walking time
							
								double walkTimeA = walkTime+walking_times.getDistance(L, w)+walking_times.getDistance(v,L); 	//Movimiento de ps2 a un cliente + De vuelta desde el last client al ps2
								double walkDistA = walkDist+walking_distances.getDistance(L, w)+walking_distances.getDistance(v,L); 	//Movimiento de ps2 a un cliente + De vuelta desde el last client al ps2
								
								
							
							//Check if we must add the arc

							if(SubtourLimit.isRespected(tspTour, service_times, l, m, p, walkTimeA, servTime) && walkDistA <= route_walkdist_limit) {
								
								//Parking time:
								
									double parkTime = 0;
									if(l != p) {
										parkTime = GlobalParameters.PARKING_TIME_MIN;
									}
		
								//Driving time and distances	
								
									double divTimeA = driving_times.getDistance(k2, L); 						//Ir del ps1 al ps2
									double divDisA = driving_distances.getDistance(k2, L); 							//Ir del ps1 al ps2
									
									
								//Update total time
								
									double totTimeA = walkTimeA+divTimeA+parkTime+servTime;
									
									if(p >= l) {
										pH.addArc(l+","+m,p+","+j,arcCost(divDisA,totTimeA),totTimeA,walkDistA);
										PulseNode nodeI = pH.getNodes().get(l+","+m);
										PulseNode nodeF = pH.getNodes().get(p+","+j);
										if(totTimeA + nodeI.getMinTime()[1] < nodeF.getMinTime()[1]) {
											nodeF.getMinTime()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinTime()[0];
											nodeF.getMinTime()[1] = totTimeA + nodeI.getMinTime()[1];
											nodeF.getMinTime()[2] = walkDistA + nodeI.getMinTime()[2];
										}
										if(arcCost(divDisA,totTimeA) + nodeI.getMinCost()[0] < nodeF.getMinCost()[0]) {
											nodeF.getMinCost()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinCost()[0];
											nodeF.getMinCost()[1] = totTimeA + nodeI.getMinCost()[1];
											nodeF.getMinCost()[2] = walkDistA + nodeI.getMinCost()[2];
										}
										
										if(walkDistA + nodeI.getMinDist()[2] < nodeF.getMinDist()[2]) {
											nodeF.getMinDist()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinDist()[0];
											nodeF.getMinDist()[1] = totTimeA + nodeI.getMinDist()[1];
											nodeF.getMinDist()[2] = walkDistA + nodeI.getMinDist()[2];
										}
									}
								
							}
						}
					}
			}
	}
	
	/**
	 * This method adds only the new arcs !! This is excelent
	 * @param i vertical coordinate - parking spot
	 * @param k horizontal coordinate - client
	 * @param last maximum horizontal coordinate
	 * @param beg initial vertical coordinate
	 */
	public void develop2(int l,int m,int last,int beg,PulseHandler pH,TSPSolution tspTour){
		
		//Initialize:

			double walkTime = 0;
			double walkDist = 0;
			double servTime = 0;
			
			int w = tspTour.get(m); //Client!
			int u = w;
			
		//Main loop:
				
			for(int j = m+1;j<last;j++) {
				int v = tspTour.get(j-1); 	//Client!
				walkTime+=walking_times.getDistance(u, v);	//Going forward (between clients)
				walkDist+=walking_distances.getDistance(u, v);	//Going forward (between clients)
				servTime+=service_times.get(v) ;
				u = v;
			}
			
			for(int j = last;j<=last;j++) {
				int v = tspTour.get(j-1); 	//Client!
				walkDist+=walking_distances.getDistance(u, v);//Going forward (between clients)
				walkTime+=walking_times.getDistance(u, v);//Going forward (between clients)
				servTime+=service_times.get(v);
				
				u = v;
			
					for(int p = beg;p<=last;p++) {
						if(p<=j) {
							
							//Update locations:

							int L = tspTour.get(p-1); //Parking spot!
							
							int k2 = tspTour.get(l-1); //Parking spot!	

						//Update walking time
							double walkDistA = walkDist+walking_distances.getDistance(L, w)+walking_distances.getDistance(v,L); 	//Movimiento de ps2 a un cliente + De vuelta desde el last client al ps2
							
							double walkTimeA = walkTime+walking_times.getDistance(L, w)+walking_times.getDistance(v,L); 	//Movimiento de ps2 a un cliente + De vuelta desde el last client al ps2
							
						//Check if we must add the arc (This should go first)
						
						if(SubtourLimit.isRespected(tspTour, service_times, l, m, p, walkTimeA, servTime) && walkDistA <= route_walkdist_limit) {
							
							if((l == p) || (p == j) ) {
								
							
								//Parking time:
								
									double parkTime = 0;
									if(l != p) {
										parkTime = GlobalParameters.PARKING_TIME_MIN;
									}
		
								//Driving time and distances	
								
									double divTimeA = driving_times.getDistance(k2, L); //Ir del ps1 al ps2
									double divDisA = driving_distances.getDistance(k2, L); //Ir del ps1 al ps2
									
									
								//Update total time
								
									double totTimeA = walkTimeA+divTimeA+parkTime+servTime;
								
									if(p >= l) {
										pH.addArc(l+","+m,p+","+j,arcCost(divDisA,totTimeA),totTimeA,walkDistA);
										PulseNode nodeI = pH.getNodes().get(l+","+m);
										PulseNode nodeF = pH.getNodes().get(p+","+j);
										if(totTimeA + nodeI.getMinTime()[1] < nodeF.getMinTime()[1]) {
											nodeF.getMinTime()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinTime()[0];
											nodeF.getMinTime()[1] = totTimeA + nodeI.getMinTime()[1];
											nodeF.getMinTime()[2] = walkDistA + nodeI.getMinTime()[2];
										}
										if(arcCost(divDisA,totTimeA) + nodeI.getMinCost()[0] < nodeF.getMinCost()[0]) {
											nodeF.getMinCost()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinCost()[0];
											nodeF.getMinCost()[1] = totTimeA + nodeI.getMinCost()[1];
											nodeF.getMinCost()[2] = walkDistA + nodeI.getMinCost()[2];
										}
										
										if(walkDistA + nodeI.getMinDist()[2] < nodeF.getMinDist()[2]) {
											nodeF.getMinDist()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinDist()[0];
											nodeF.getMinDist()[1] = totTimeA + nodeI.getMinDist()[1];
											nodeF.getMinDist()[2] = walkDistA + nodeI.getMinDist()[2];
										}
									}
							}
						}
					
					}
				}
			}
	}

	/**
	 * This method adds only the new arcs !! This is excellent
	 * @param i vertical coordinate - parking spot
	 * @param k horizontal coordinate - client
	 * @param last maximum horizontal coordinate
	 * @param beg initial vertical coordinate
	 */
	public void developFirst2(int l,int m,int last,int beg,PulseHandler pH,TSPSolution tspTour){
		
		//Initialize:

			double walkTime = 0;
			double walkDist = 0;
			double servTime = 0;
			
			servTime+=service_times.get(tspTour.get(m-1));
			
			
			int w = tspTour.get(m); //Client!
			int u = w;
			
		//Main loop:
				
			for(int j = m+1;j<last;j++) {
				int v = tspTour.get(j-1); 		//Client!
				walkTime+=walking_times.getDistance(u, v);		//Going forward (between clients)
				walkDist+=walking_distances.getDistance(u, v);		//Going forward (between clients)
				servTime+=service_times.get(v);
				u = v;
			}
			
			for(int j = last;j<=last;j++) {
				int v = tspTour.get(j-1); 	//Client!
				walkDist+=walking_distances.getDistance(u, v);	//Going forward (between clients)
				
				walkTime+=walking_times.getDistance(u, v);	//Going forward (between clients)
				servTime+=service_times.get(v);
				
				u = v;
			
					for(int p = beg;p<=last;p++) {
						if(p<=j) {
							
							//Update locations:

							int L = tspTour.get(p-1); //Parking spot!
							
							int k2 = tspTour.get(l-1); 	//Parking spot!	

						//Update walking time
							double walkDistA = walkDist+walking_distances.getDistance(L, w)+walking_distances.getDistance(v,L); 	//Movimiento de ps2 a un cliente + De vuelta desde el last client al ps2
							
							double walkTimeA = walkTime+walking_times.getDistance(L, w)+walking_times.getDistance(v,L); 	//Movimiento de ps2 a un cliente + De vuelta desde el last client al ps2
							
						//Check if we must add the arc (This should go first)
						
						if(SubtourLimit.isRespected(tspTour, service_times, l, m, p, walkTimeA, servTime) && walkDistA <= route_walkdist_limit) {
							
							if((l == p) || (p == j) ) {
								
								//Parking time:
								
									double parkTime = 0;
									if(l != p) {
										parkTime = GlobalParameters.PARKING_TIME_MIN;
									}
		
								//Driving time and distances	
								
									double divTimeA = driving_times.getDistance(k2, L); //Ir del ps1 al ps2
									double divDisA = driving_distances.getDistance(k2, L); 	//Ir del ps1 al ps2
	
								//Update total time
								
									double totTimeA = walkTimeA+divTimeA+parkTime+servTime;
								
									if(p >= l) {
										pH.addArc(l+","+m,p+","+j,arcCost(divDisA,totTimeA),totTimeA,walkDistA);
										PulseNode nodeI = pH.getNodes().get(l+","+m);
										PulseNode nodeF = pH.getNodes().get(p+","+j);
										if(totTimeA + nodeI.getMinTime()[1] < nodeF.getMinTime()[1]) {
											nodeF.getMinTime()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinTime()[0];
											nodeF.getMinTime()[1] = totTimeA + nodeI.getMinTime()[1];
											nodeF.getMinTime()[2] = walkDistA + nodeI.getMinTime()[2];
										}
										if(arcCost(divDisA,totTimeA) + nodeI.getMinCost()[0] < nodeF.getMinCost()[0]) {
											nodeF.getMinCost()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinCost()[0];
											nodeF.getMinCost()[1] = totTimeA + nodeI.getMinCost()[1];
											nodeF.getMinCost()[2] = walkDistA + nodeI.getMinCost()[2];
										}
										
										if(walkDistA + nodeI.getMinDist()[2] < nodeF.getMinDist()[2]) {
											nodeF.getMinDist()[0] = arcCost(divDisA,totTimeA) + nodeI.getMinDist()[0];
											nodeF.getMinDist()[1] = totTimeA + nodeI.getMinDist()[1];
											nodeF.getMinDist()[2] = walkDistA + nodeI.getMinDist()[2];
										}
									}
							}
						}
					
					}
				}
			}
	}
	
	
	/**
	 * Cost of a part of the route: its total time (driving, parking, walking and services) or the distance driven
	 */
	private static double arcCost(double driving_distance, double total_time) {
		return total_time;
	}
	
	/**
	 * This method recovers the route
	 * @param route
	 * @return
	 */
	public String recoverRoute(ArrayList<String> route,TSPSolution tspTour,String ID) {
		String rta = "";
		rta+="CD -> ";
		for(int i=route.size()-1;i>=3;i--) {
			String[] nodeId1 = route.get(i).split(",");
			String[] nodeId2 = route.get(i-1).split(",");
			int i1 = Integer.parseInt(nodeId1[0]);
			int j1 = Integer.parseInt(nodeId1[1]);
			int i2 = Integer.parseInt(nodeId2[0]);
			int j2 = Integer.parseInt(nodeId2[1]);
			rta+=calculateRouteAux(i1-1,j1-1,i2-1,j2-1,tspTour)+" || ";
		}
		
		String[] nodeId1 = route.get(2).split(",");
		String[] nodeId2 = route.get(1).split(",");
		int i1 = Integer.parseInt(nodeId1[0]);
		int j1 = Integer.parseInt(nodeId1[1]);
		int i2 = Integer.parseInt(nodeId2[0]);
		int j2 = Integer.parseInt(nodeId2[1]);
		rta+=calculateRouteAux(i1-1,j1-1,i2-1,j2-1,tspTour)+" -> CD ";
		return rta;
	}
	
	/**
	 * 
	 * @param i1
	 * @param j1
	 * @param i2
	 * @param j2
	 * @return
	 */
	public String calculateRouteAux(int i1, int j1, int i2, int j2,TSPSolution tspTour) {
		String route = "";
		if(i1 == i2) {
			route+=not_served_ids.get(tspTour.get(i1))+" --- ";
			for(int j = j1+1; j<=j2;j++) {
				if(j>i1) {
					route+=not_served_ids.get(tspTour.get(j))+" --- ";
				}
			}
			route+=not_served_ids.get(tspTour.get(i2));
		}else if(j2 == i2 && j1 + 1 == j2) {
			route+=not_served_ids.get(tspTour.get(i1))+" -> "+not_served_ids.get(tspTour.get(i2));
		}else {
			route+=not_served_ids.get(tspTour.get(i1))+" -> "+not_served_ids.get(tspTour.get(i2));
			for(int j = j1+1; j<=j2;j++) {
				if(j != i2 || (j>j1+1 && j<j2)) {
					route+=" --- "+not_served_ids.get(tspTour.get(j));
				}
			}
			route+=" --- "+not_served_ids.get(tspTour.get(i2));
		}
		return route;
	}
}
