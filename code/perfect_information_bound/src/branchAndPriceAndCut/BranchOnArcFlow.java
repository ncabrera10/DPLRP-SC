package branchAndPriceAndCut;

import java.util.Arrays;
import java.util.Hashtable;
import java.util.Iterator;
import java.util.List;
import java.util.Set;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.AbstractBranchCreator;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.BAPNode;
//import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.RoutePattern;
import dataStructures.Arc;
import dataStructures.GraphManager;
import parameters.GlobalParameters;
import pricingProblem.PricingProblem;
import columnGeneration.CG;


/**
 * This class implements the branching decisions on the flow through an arc
 * Basically:
 * 1. It searches the arc that we should use for branching
 * 2. It generates the new BAP nodes based on the branching decisions
 * 3. It checks if it is possible to branch on an arc
 * @author nicolas.cabrera-malik
 *
 */

public final class BranchOnArcFlow extends  AbstractBranchCreator<CG,RoutePattern,PricingProblem>{
	
	/**
	 * Arc in which we will branch
	 */
	private Arc arcForBranching = null;
	
	/**
	 * The pricing problem
	 */
	private PricingProblem pricingProblem=null;
	
	/**
	 * A character indicating if we branched on a driving or a walking arc 
	 */
	private String branchingOnDrivingOrWalking = null;

	/**
	 * This method creates an instance of the branch on arc object
	 * @param modelData
	 * @param pricingProblems
	 */
	public BranchOnArcFlow(CG modelData, List<PricingProblem> pricingProblems) {
		
		super(modelData,pricingProblems);
	}

	/**
	 * This method determines on which arc we are going to branch
	 * @param solution Fractional column generation solution
	 * @return true if a fractional arc exists
	 */
	@Override
	protected boolean canPerformBranching(List<RoutePattern> solution) {
		
		//Step 0: Reset values
		
		pricingProblem = null;
		arcForBranching = null;
		
		// Check 1: if we should branch on the arc flow variables:
		
		
			//Check the solution
			
				// Initialize two hashtables to store the total value of an arc in the current solution
				
				Hashtable<String,Double> arc_values = new Hashtable<String,Double>(); //Driving arcs
				Hashtable<String,Double> arc_values_w = new Hashtable<String,Double>(); //Walking arcs
			
				// Calculate the value of each arc:
				
					for(int i = 0;i < solution.size();i++) {
						
						// Retrieve the current path:
						
						RoutePattern currentPath = solution.get(i);
						if(currentPath.isArtif) {
							continue;
						}
						
						// Recover the route associated to the path:
						
						String base = currentPath.route;
						
						// Recover the arcs in the route:
						
						String[] arcs = base.split(";");
						
						// Iterate over all arcs:
						
						for(int j = 0;j<arcs.length;j++) {
							String arc_act = arcs[j].replaceAll("[()]","");
							String[] nodes = arc_act.split("-");
							if(nodes.length > 1) { //Driving arc
								if(!arc_values.containsKey(arc_act)) {
									arc_values.put(arc_act,currentPath.value);
								}else {
									arc_values.put(arc_act,currentPath.value + arc_values.get(arc_act));
								}
							}else {
								if(!arc_values_w.containsKey(arc_act)) {
									arc_values_w.put(arc_act,currentPath.value);
								}else {
									arc_values_w.put(arc_act,currentPath.value + arc_values_w.get(arc_act));
								}
							}
						}
					}
			
				// Get the final list of candidates:
				
					int numFracArcs = 0;
					Set<String> setOfKeys = arc_values.keySet();
			        Iterator<String> itr = setOfKeys.iterator();
	        
		        // Initialize the hashtables to store the arc values:
				
			        Hashtable<String,Double> candidates_d = new Hashtable<String,Double>();
			        
			        while (itr.hasNext()) {
			        	 
			            String key = itr.next(); //Note that we try to ignore arcs going or incoming to the depot
			            if(!key.contains(""+(GraphManager.end_depot.id)) && arc_values.get(key) < 1-Math.pow(10,-GlobalParameters.PRECISION)) {
			            	candidates_d.put(key, arc_values.get(key));
			            	numFracArcs++;
			            }
			            
			        }
			        
			        Set<String> setOfKeys_w = arc_values_w.keySet();
			        Iterator<String> itr_w = setOfKeys_w.iterator();
		        
			     // Initialize the hashtables to store the arc values:
			
			        Hashtable<String,Double> candidates_w = new Hashtable<String,Double>();
			        
			        while (itr_w.hasNext()) {
			        	 
			            String key = itr_w.next();  //Note that we try to ignore arcs going or incoming to the depot
			            if((!key.contains(""+(GraphManager.end_depot.id)) && arc_values_w.get(key) < 1-Math.pow(10,-GlobalParameters.PRECISION))) {
			            	candidates_w.put(key, arc_values_w.get(key));
			            	numFracArcs++;
			            }
			            
			        }
	        
	        //Once we have our candidates, we search for the one with the closest value to 0.5.
	        
	        String selected_arc = "";
	        Double value_selected_arc = 0.0;
	        
	        // If we should prioritize the driving arcs:
	       
	        	setOfKeys = candidates_d.keySet();
	            itr = setOfKeys.iterator();
	           
	            while (itr.hasNext()) {
	            	 
	                String key = itr.next();
	                if(!CG.forbiddenArcs.containsKey(key)) {
	                    if(Math.abs(0.5-value_selected_arc) > Math.abs(0.5-candidates_d.get(key))) {
	                    	value_selected_arc = candidates_d.get(key);
	                    	branchingOnDrivingOrWalking = "driving";
	                    	selected_arc = key;
	                    }
	                }
	                
	            }
	            
	            // Only if we were not able to use a driving arc, we consider the walking arcs:
	            
	            if(selected_arc == "") {
	            	setOfKeys = candidates_w.keySet();
	                itr = setOfKeys.iterator();
	                
	                while (itr.hasNext()) {
	                	 
	                    String key = itr.next();
	                    if(!CG.forbiddenArcs.containsKey(key)) {
	        	            if(Math.abs(0.5-value_selected_arc) > Math.abs(0.5-candidates_w.get(key))) {
	        	            	branchingOnDrivingOrWalking = "walking";
	        	            	value_selected_arc = candidates_w.get(key);
	        	            	selected_arc = key;
	        	            }
	                    }
	                }
	            }
	            
	        
	        
	        // In the rare case in which we were not able to select an arc, we try again but including arcs 
	        	//leaving from the depot
	        
			if(selected_arc == "") {
				return false; // The arcs of the depot follow from the others
			}
			if(selected_arc == "") {
				
				numFracArcs = 0;
				setOfKeys = arc_values.keySet();
		        itr = setOfKeys.iterator();
		        
		        // Initialize the hashtables to store the arc values:
				
		        candidates_d = new Hashtable<String,Double>();
		        
		        while (itr.hasNext()) {
		        	 
		            // Getting key of a particular entry
		            String key = itr.next();
	
		            if(arc_values.get(key) < 1-Math.pow(10,-GlobalParameters.PRECISION)) {
		            	candidates_d.put(key, arc_values.get(key));
		            	numFracArcs++;
		            }
		            
		        }
		        
		        setOfKeys_w = arc_values_w.keySet();
		        itr_w = setOfKeys_w.iterator();
		        
		        // Initialize the hashtables to store the arc values:
				
		        candidates_w = new Hashtable<String,Double>();
		        
		        while (itr_w.hasNext()) {
		        	 
		            // Getting key of a particular entry
		            String key = itr_w.next();
		            if((arc_values_w.get(key) < 1-Math.pow(10,-GlobalParameters.PRECISION))) {
		            	candidates_w.put(key, arc_values_w.get(key));
		            	numFracArcs++;
		            }
		            
		        }
		        
		        //Print:
		        
		        setOfKeys = candidates_d.keySet();
		        itr = setOfKeys.iterator();
		        selected_arc = "";
		        value_selected_arc = 0.0;
		        
		        while (itr.hasNext()) {
		        	 
		            // Getting key of a particular entry
		            String key = itr.next();
	
		            if(!CG.forbiddenArcs.containsKey(key)) {
		                if(Math.abs(0.5-value_selected_arc) > Math.abs(0.5-candidates_d.get(key))) {
		                	value_selected_arc = candidates_d.get(key);
		                	branchingOnDrivingOrWalking = "driving";
		                	selected_arc = key;
		                }
		            }
		            
		        }
		        
		        setOfKeys = candidates_w.keySet();
		        itr = setOfKeys.iterator();
		        
		        while (itr.hasNext()) {
		        	 
		            // Getting key of a particular entry
		            String key = itr.next();
		            if(!CG.forbiddenArcs.containsKey(key)) {
			            if(Math.abs(0.5-value_selected_arc) > Math.abs(0.5-candidates_w.get(key))) {
			            	branchingOnDrivingOrWalking = "walking";
			            	value_selected_arc = candidates_w.get(key);
			            	selected_arc = key;
			            }
		            }
		        }
		        if(selected_arc == "") {
					return false;
		        }else {
		        	String arc_key = selected_arc;
	
		        	if(GlobalParameters.PRINT_IN_CONSOLE) {
		        		System.out.println("Selected arc: "+selected_arc+" - "+value_selected_arc+" - Options: "+numFracArcs);
		        	}
		        	
					//Take the selected arc:
					
					arcForBranching = GraphManager.arcs.get(arc_key);
					
					//Select the pricing problem:
					
					pricingProblem = pricingProblems.get(0);

					return(true);
		        }
			}else {
				
				String arc_key = selected_arc;
	
				//Take the selected arc:
				
				arcForBranching = GraphManager.arcs.get(arc_key);
				
				//Select the pricing problem:
				
				pricingProblem = pricingProblems.get(0);

				
				return(true);
			}

		
	}

	/**
	 * Create the branches:
	 * 
	 * Branch 1: arc must be used 
	 * Branch 2: arc must not used
	 * 
	 * @param parentNode Fractional node on which we branch
	 * @return List of child nodes
	 */
	@Override
	protected List<BAPNode<CG, RoutePattern>> getBranches(BAPNode<CG, RoutePattern> parentNode) {
		
		// We are not longer at the root node:
		
			CG.stillAtTheRootNode = false;
		
		// Create the branches:

			// Branch 1: remove the arc:
			
			RemoveArc branchingDecision1 = new RemoveArc(pricingProblem,arcForBranching,branchingOnDrivingOrWalking,parentNode.getInequalities());
			BAPNode<CG,RoutePattern> node1 = this.createBranch(parentNode, branchingDecision1, parentNode.getInitialColumns(), parentNode.getInequalities());
			
			// Walking arc: two branches where it is used, see ForbidArcs

			if(branchingOnDrivingOrWalking.equals("walking")) {
				int i = arcForBranching.getTail().id;
				int j = arcForBranching.getHead().id;
				return(Arrays.asList(node1,
						this.createBranch(parentNode, ForbidArcs.walkToServe(i, j), parentNode.getInitialColumns(), parentNode.getInequalities()),
						this.createBranch(parentNode, ForbidArcs.walkBack(i, j), parentNode.getInitialColumns(), parentNode.getInequalities())));
			}
			
			// Branch 2: fix the arc:
			
			FixArc branchingDecision2 = new FixArc(pricingProblem,arcForBranching,branchingOnDrivingOrWalking,parentNode.getInequalities());
			BAPNode<CG,RoutePattern> node2 = this.createBranch(parentNode, branchingDecision2, parentNode.getInitialColumns(), parentNode.getInequalities());

			return(Arrays.asList(node1,node2));
	
	}
	
}
