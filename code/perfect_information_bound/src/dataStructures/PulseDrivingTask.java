package dataStructures;

import java.util.ArrayList;

import pricingProblem.PricingProblem_Handler;

public class PulseDrivingTask implements Runnable{

	double[] PWeights;
	ArrayList<Integer> Path;
	ArrayList<String> PathM;
	int Thread;
	int Thread2;
	Node Head;

	public PulseDrivingTask(Node head,double[] weights, ArrayList<Integer> path, ArrayList<String> pathM,int thread) {
		
		PWeights = weights.clone();
		Path = new ArrayList<Integer>();
		PathM = new ArrayList<String>();
		Thread = thread;
		Head = head;
		
		for (int i = 0; i < path.size(); i++) {
			Path.add(path.get(i));
		}
		for (int i = 0; i < pathM.size(); i++) {
			PathM.add(pathM.get(i));
		}
	}
	@Override
	public void run() {
		try {

			// Update the subset row inequalities counts:
			
			if(Head instanceof CustomerNode) {
				for(Integer id_cut:Head.subsetRow_ids) {
					if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+Thread)) {
						PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+Thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+Thread)+1);

					}
				}
			}
			
			// Mark the node as visited:
			
			GraphManager.visitedMT[0][Thread] = 1;
			
			// Propagate the pulse:
			
			Head.pulseMT_driving(PWeights,Path,PathM, Thread);
			
			// Unmark the node and update the subset row inequalities:
			
			GraphManager.visitedMT[0][Thread] = 0;
			if(Head instanceof CustomerNode) {
				for(Integer id_cut:Head.subsetRow_ids) {
					if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+Thread)) {
						PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+Thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+Thread)-1);

					}
				}
			}	
				
			
		} catch (InterruptedException e) {
			e.printStackTrace();
		}
	}
	
}
